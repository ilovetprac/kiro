/*
 * laser_cross.ino
 * ---------------
 * Stationary laser fine-alignment target for the AGV charger project
 * (github.com/ilovetprac/kiro). This runs on a WEMOS/LOLIN32 Lite (ESP32
 * WROOM, classic 2.4 GHz) mounted on the FIXED charging station. The AGV
 * carries the laser on its X/Y head; this board carries a 5-photodiode cross
 * (BPW34 x5) and streams a correction over Bluetooth Classic (SPP) to the
 * Raspberry Pi 4B on the AGV.
 *
 * Role in the system
 * ==================
 *   Camera coarse stage (existing): aruco_ir_depth_node -> gpio_stepper_node
 *   gets the head roughly centred. THEN this laser stage takes over for the
 *   fine, closed-loop centring:
 *
 *     AGV laser  --beam-->  [ U D L R C ] cross on this ESP32
 *                               |
 *                               |  compute discrete direction + lock
 *                               v
 *                          Bluetooth SPP  -->  Pi laser_fine_align_node
 *                                              steps X/Y until CENTERED
 *
 * Sensor geometry (the 5-element cross)
 * =====================================
 *   Five BPW34 photodiodes arranged as a plus sign, ALL COPLANAR:
 *
 *                 [U]
 *              [L][C][R]
 *                 [D]
 *
 *   L-to-R centre spacing = 15 mm, U-to-D = 15 mm (7.5 mm centre to each).
 *   C (centre) is the dedicated LOCK confirmation: the beam is truly centred
 *   only when C is the brightest AND no outer element is strongly lit. This
 *   removes the quadrant-detector ambiguity where "all four balanced" is also
 *   true when the beam has fallen off the detector entirely.
 *
 * Wiring (per BPW34, photoconductive / reverse-biased, "brighter = higher")
 * =========================================================================
 *   3V3 --> cathode [BPW34] anode --+--> ESP32 ADC pin
 *                                   |
 *                                [ R_load ]   (same value on all five)
 *                                   |
 *                                  GND
 *   Cathode = the lead at the chamfered corner of the BPW34 package. If a
 *   channel reads flat regardless of light, the diode is reversed: swap leads.
 *
 *   ADC pins (ADC1 only — ADC2 is unusable while the radio is on):
 *     U = GPIO36 (VP)   D = GPIO39 (VN)   L = GPIO34   R = GPIO35   C = GPIO32
 *   Power all five cathodes from 3V3. Tie the ESP32 GND, all five R_load
 *   grounds, and the laser's ground together. NEVER feed 5 V into an ADC pin.
 *
 * Bluetooth output
 * ================
 *   Device name advertised for pairing: "LaserCross" (change BT_NAME below).
 *   One ASCII frame is sent ~SEND_HZ times/sec, NMEA-style with an XOR
 *   checksum so the Pi can reject partial/corrupt frames and detect drops:
 *
 *     $LA,<seq>,<ms>,<mx>,<my>,<lock>,<U>,<D>,<L>,<R>,<C>*<hh>\r\n
 *
 *       seq   running uint32 (wraps) — Pi uses it to count dropped frames
 *       ms    millis() on this board — for jitter/age checks (Pi re-stamps)
 *       mx    X direction for the AGV head: L | R | - (- = no X correction)
 *       my    Y direction for the AGV head: U | D | - (- = no Y correction)
 *       lock  1 = beam centred on C (stop), 0 = not centred
 *       U..C  per-element reading after dark-subtraction, 0..4095 (raw-ish)
 *       hh    XOR of all chars between '$' and '*', two hex digits
 *
 *   Direction convention (what the Pi should DO):
 *     mx = L  -> beam is to the RIGHT of centre  -> move head so beam goes LEFT
 *     mx = R  -> beam is to the LEFT  of centre  -> move head so beam goes RIGHT
 *     my = U  -> beam is BELOW centre            -> move head so beam goes UP
 *     my = D  -> beam is ABOVE centre            -> move head so beam goes DOWN
 *   i.e. mx/my name the direction the BEAM SPOT must travel on the cross to
 *   reach C. The Pi maps that to stepper direction (and inverts per axis).
 *
 * Calibration you must do once (see the serial-USB helper below)
 * ==============================================================
 *   Open the Arduino Serial Monitor over USB (115200). The board also prints
 *   the same values there as human-readable text, plus the measured ambient
 *   (dark) level at boot. Use it to set LIT_THRESHOLD and confirm directions
 *   before relying on the Bluetooth link.
 *
 * Author: generated for the kiro AGV project. Hardware not testable in CI;
 * verify on the bench before trusting the alignment.
 */

#include "BluetoothSerial.h"

// ---- Bluetooth Classic (SPP) ----
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Bluetooth Classic is not enabled. In Arduino IDE select an ESP32 "\
       "board with 'Bluedroid' Bluetooth (the classic ESP32/WROOM), not an "\
       "ESP32-S2/S3/C3 which only has BLE."
#endif

static const char *BT_NAME = "LaserCross";  // name the Pi pairs with
BluetoothSerial SerialBT;

// ---- Sensor pins (ADC1) ----
static const int PIN_U = 36;  // VP  - up
static const int PIN_D = 39;  // VN  - down
static const int PIN_L = 34;  //      - left
static const int PIN_R = 35;  //      - right
static const int PIN_C = 32;  //      - centre (lock)

// ---- Tuning (adjust on the bench; see calibration note above) ----
// Any element reading above LIT_THRESHOLD (after dark-subtraction) counts as
// "the beam is on this element". Set it comfortably between your ambient
// reading (ideally near 0 with the load resistor you chose) and the laser
// reading. With room light ~0 and laser ~4095, 1500 is a safe midpoint.
static int LIT_THRESHOLD = 1500;

// How many consecutive loops a state must hold before we believe it. Debounces
// flicker from a moving beam / vibration so the Pi doesn't chatter the motors.
static const int DEBOUNCE_COUNTS = 3;

// Frame rate on the Bluetooth link. 20 Hz is plenty for a step-and-recheck
// loop and keeps latency low without flooding SPP.
static const int   SEND_HZ   = 20;
static const long  SEND_MS   = 1000L / SEND_HZ;

// Oversampling per element to steady each reading.
static const int   ADC_AVG   = 16;

// Dark-level baseline, measured at boot with (ideally) no laser on the cross.
// Subtracted from every reading so ambient light is rejected. Re-measured on
// demand if you send 'z' over the USB serial monitor.
static int darkU = 0, darkD = 0, darkL = 0, darkR = 0, darkC = 0;

// ---- State ----
static uint32_t g_seq = 0;
static long     g_lastSend = 0;

// Debounce accumulators for the decided direction/lock.
static char g_mx = '-', g_my = '-';
static int  g_lock = 0;
static char g_mxCand = '-', g_myCand = '-';
static int  g_lockCand = 0;
static int  g_mxHold = 0, g_myHold = 0, g_lockHold = 0;

static int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < ADC_AVG; i++) {
    sum += analogRead(pin);
    delayMicroseconds(150);
  }
  return (int)(sum / ADC_AVG);
}

// Measure the ambient baseline for each channel. Call with no laser on the
// cross. Takes a longer average for a stable zero.
static void measureDark() {
  const int N = 64;
  long u = 0, d = 0, l = 0, r = 0, c = 0;
  for (int i = 0; i < N; i++) {
    u += analogRead(PIN_U); d += analogRead(PIN_D); l += analogRead(PIN_L);
    r += analogRead(PIN_R); c += analogRead(PIN_C);
    delay(2);
  }
  darkU = u / N; darkD = d / N; darkL = l / N;
  darkR = r / N; darkC = c / N;
  Serial.printf("[dark] U:%d D:%d L:%d R:%d C:%d\n",
                darkU, darkD, darkL, darkR, darkC);
}

// Clamp a dark-subtracted reading to [0, 4095].
static inline int sub(int raw, int dark) {
  int v = raw - dark;
  if (v < 0) v = 0;
  if (v > 4095) v = 4095;
  return v;
}

// Build and send one NMEA-style frame over Bluetooth (and echo to USB).
static void sendFrame(int U, int D, int L, int R, int C,
                      char mx, char my, int lock) {
  char body[96];
  int n = snprintf(body, sizeof(body),
                   "LA,%lu,%lu,%c,%c,%d,%d,%d,%d,%d,%d",
                   (unsigned long)g_seq, (unsigned long)millis(),
                   mx, my, lock, U, D, L, R, C);

  // XOR checksum over the body (everything between '$' and '*').
  uint8_t cs = 0;
  for (int i = 0; i < n; i++) cs ^= (uint8_t)body[i];

  char line[112];
  snprintf(line, sizeof(line), "$%s*%02X\r\n", body, cs);

  SerialBT.print(line);   // to the Pi
  Serial.print(line);     // to the USB monitor for debugging
  g_seq++;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  analogReadResolution(12);                 // 0..4095
  int pins[5] = {PIN_U, PIN_D, PIN_L, PIN_R, PIN_C};
  for (int i = 0; i < 5; i++) {
    // Full-scale ~0..3.1 V input range. Constant name differs across core
    // versions; ADC_11db works on the classic ESP32 Arduino core.
    analogSetPinAttenuation(pins[i], ADC_11db);
  }

  Serial.println();
  Serial.println("LaserCross: 5-element BPW34 fine-alignment target");
  Serial.println("Measuring ambient (keep the laser OFF the cross)...");
  measureDark();
  Serial.printf("LIT_THRESHOLD=%d  SEND_HZ=%d\n", LIT_THRESHOLD, SEND_HZ);
  Serial.println("Send 'z' over USB to re-measure dark level.");

  if (!SerialBT.begin(BT_NAME)) {
    Serial.println("ERROR: Bluetooth failed to start.");
  } else {
    Serial.printf("Bluetooth up. Pair the Pi with: %s\n", BT_NAME);
  }
}

void loop() {
  // Allow a USB command to re-zero the dark level between runs.
  if (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'z' || ch == 'Z') {
      Serial.println("Re-measuring ambient (laser OFF)...");
      measureDark();
    }
  }

  long now = millis();
  if (now - g_lastSend < SEND_MS) return;
  g_lastSend = now;

  // ---- Read + dark-subtract the five elements ----
  int U = sub(readAvg(PIN_U), darkU);
  int D = sub(readAvg(PIN_D), darkD);
  int L = sub(readAvg(PIN_L), darkL);
  int R = sub(readAvg(PIN_R), darkR);
  int C = sub(readAvg(PIN_C), darkC);

  bool u = U > LIT_THRESHOLD;
  bool d = D > LIT_THRESHOLD;
  bool l = L > LIT_THRESHOLD;
  bool r = R > LIT_THRESHOLD;
  bool c = C > LIT_THRESHOLD;
  bool anyOuter = u || d || l || r;

  // ---- Decide the correction (candidate, pre-debounce) ----
  // Direction = where the beam spot must MOVE on the cross to reach C.
  char mxCand = '-';
  char myCand = '-';
  if (r && !l) mxCand = 'L';   // spot on the right  -> it must move LEFT
  if (l && !r) mxCand = 'R';   // spot on the left   -> it must move RIGHT
  if (u && !d) myCand = 'D';   // spot above centre  -> it must move DOWN
  if (d && !u) myCand = 'U';   // spot below centre  -> it must move UP

  // LOCK: centre element lit and NO outer element strongly lit. This is the
  // dedicated centre-diode confirmation that a plain 4-quadrant can't give.
  int lockCand = (c && !anyOuter) ? 1 : 0;

  // ---- Debounce each decision independently ----
  if (mxCand == g_mxCand) { if (g_mxHold < DEBOUNCE_COUNTS) g_mxHold++; }
  else { g_mxCand = mxCand; g_mxHold = 1; }
  if (g_mxHold >= DEBOUNCE_COUNTS) g_mx = g_mxCand;

  if (myCand == g_myCand) { if (g_myHold < DEBOUNCE_COUNTS) g_myHold++; }
  else { g_myCand = myCand; g_myHold = 1; }
  if (g_myHold >= DEBOUNCE_COUNTS) g_my = g_myCand;

  if (lockCand == g_lockCand) { if (g_lockHold < DEBOUNCE_COUNTS) g_lockHold++; }
  else { g_lockCand = lockCand; g_lockHold = 1; }
  if (g_lockHold >= DEBOUNCE_COUNTS) g_lock = g_lockCand;

  // When locked, suppress any residual direction so the Pi gets a clean stop.
  char outMx = g_lock ? '-' : g_mx;
  char outMy = g_lock ? '-' : g_my;

  sendFrame(U, D, L, R, C, outMx, outMy, g_lock);
}
