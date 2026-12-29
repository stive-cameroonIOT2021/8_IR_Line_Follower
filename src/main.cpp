// Analog IR line follower -- Arduino Nano (8 sensors) or Uno (6 sensors), 4WD TT-motor chassis.
// The board is chosen by the PlatformIO environment (platformio.ini): nano / nano_old / uno.
// Control logic ported from the ESP32 QTR line follower (Espressif_IDE/line_follower):
//   - PD on the line position (0 = leftmost sensor ... 1000 per sensor), fixed 3 ms loop
//   - an outermost sensor seeing the line = corner ahead: slow down, remember that side
//   - line lost: pivot toward that side until the line is back NEAR THE CENTER, then PD
//   - soft start ramp
// Kept for this robot: analog IR reading with grout rejection, 4WD turn floor.
//
// HOW TO USE
//   1. Power on: nothing moves. LED blinks slowly = waiting for the scan.
//   2. Press 1: SCAN for SCAN_MS (LED blinks fast). Slide the robot by hand left/right
//      across the tape so every sensor sees both tape and tile.
//      When the scan ends the LED stays ON. Put the robot on the line.
//      (If the scan was poor, the last good values are kept; Serial Monitor tells you.)
//   3. Press 2: START_DELAY_MS to take your hand away (LED flickers), then GO (LED off).
//      Press 3: STOP (LED ON). Press again: GO again.
//   If the robot stops by itself the LED blinks once: line lost and not found.
//
// TEST MODES (set TEST_MODE in SETTINGS, upload, open Serial Monitor at 115200):
//   1 = MOTOR TEST: lift the wheels off the ground, press the button. Runs left side
//       forward/back, right side forward/back, both forward, spin left, spin right.
//       The Serial Monitor says what SHOULD happen at each step. Press again to abort.
//   2 = SENSOR TEST: motors stay off. Prints all sensors 10x/s with the line position
//       and a bar. LED on = line seen. Press the button to scan (SCAN_MS) like normal.
//   Set TEST_MODE back to 0 to drive.
//
// Everything you might want to change is in SETTINGS below.

#define BOARD_NANO // comment out for Uno (no A6/A7)
#include <Arduino.h>

// ============================== SETTINGS ==============================

// ---- Test mode ----
const uint8_t TEST_MODE = 0;              // 0 = drive, 1 = motor test, 2 = sensor test.
const int16_t MOTOR_TEST_SPEED = 150;     // PWM used by the motor test.
const uint16_t MOTOR_TEST_STEP_MS = 1500; // How long each motor test step runs.

// ---- Wiring ----
#if defined(BOARD_NANO)
// Nano: all 8 sensors. A6/A7 are analog-only pins, fine for sensors.
//   S1 -> A6, S2..S7 -> A0..A5 (same as the Uno), S8 -> A7.
const uint8_t N = 8;
const uint8_t SENSOR_PINS[N] = {A6, A0, A1, A2, A3, A4, A5, A7}; // S1 .. S8
#else
// Uno: no A6/A7, so only S2..S7 on A0..A5 (S1/S8 not connected).
const uint8_t N = 6;
const uint8_t SENSOR_PINS[N] = {A0, A1, A2, A3, A4, A5};         // S2 .. S7
#endif
// true = swap left/right (the LAST pin above becomes the leftmost). Check with TEST_MODE 2:
// with the line under the robot's LEFT side, the # must be on the LEFT of the bar.
const bool SENSOR_FLIP = true;

// Motor driver (L298N / TB6612 style: one PWM + IN1 + IN2 per motor).
const uint8_t MOTOR_A_PWM = 5, MOTOR_A_IN1 = 7, MOTOR_A_IN2 = 8;
const uint8_t MOTOR_B_PWM = 6, MOTOR_B_IN1 = 9, MOTOR_B_IN2 = 10;
const bool MOTOR_A_IS_LEFT = true;  // true: motor A (D5/D7/D8) drives the LEFT wheels. false: the RIGHT wheels.
const bool MOTOR_A_REVERSED = true; // Flip if motor A runs backwards when it should go forward.
const bool MOTOR_B_REVERSED = true;  // Flip if motor B runs backwards when it should go forward.

const uint8_t BUTTON_PIN = 11; // Button to GND (internal pull-up).
const uint8_t LED_PIN = 13;

// ---- Sensor calibration ----
// Your measured ADC values (higher = darker), same order as SENSOR_PINS. Used until a scan
// succeeds. S1/S8 were never measured: their values are estimates, so always scan on a Nano.
#if defined(BOARD_NANO)
const int16_t DEFAULT_TILE[N] = {670, 672, 642, 701, 640, 642, 669, 670};
const int16_t DEFAULT_TAPE[N] = {990, 993, 992, 991, 986, 983, 993, 990};
#else
const int16_t DEFAULT_TILE[N] = {672, 642, 701, 640, 642, 669};
const int16_t DEFAULT_TAPE[N] = {993, 992, 991, 986, 983, 993};
#endif
const uint32_t SCAN_MS = 5000;            // Scan time after the first press (t sec = t * 1000).
const int16_t CALIBRATION_MIN_SPAN = 120; // Each sensor must see at least this ADC difference.

// ---- Line color ----
const bool FOLLOW_WHITE = false; // false: black line on a light floor. true: white line on a dark floor.

// ---- Line detection (calibrated value 0 = floor ... 1000 = line) ----
const int16_t LINE_SEEN = 550;   // A sensor must be at least this dark to see the line.
const int16_t PEAK_WINDOW = 150; // ...and this close to the darkest sensor (ignores lighter grout).
const int16_t NOISE_FLOOR = 200; // Below this a sensor is ignored when computing the position.

// ---- PID (same units as the ESP32 version: error 1000 = one sensor spacing) ----
// ESP32 robot uses Kp 0.05, Kd 0.5 at speed 160. This slower 4WD needs less.
const float KP = 0.025f;  // Too lazy in curves -> raise. Wobbles -> lower KP or raise KD.
const float KD = 0.4f;    // Damping, per 3 ms loop. Stops the swing after finding the line.
const float KI = 0.0f;    // Rarely needed.
const uint8_t CONTROL_PERIOD_MS = 3; // Fixed loop rate (KD depends on it).

// ---- Speeds (PWM 0..255) ----
const int16_t BASE_SPEED = 60;        // Straight-line speed.
const int16_t MAX_WHEEL_SPEED = 160;  // No wheel ever goes faster.
const int16_t MAX_REVERSE_SPEED = 80; // Inner wheel may reverse this much in sharp turns.
const int16_t CURVE_SLOWDOWN = 30;    // % of BASE_SPEED removed with the line at the edge sensor.
const int16_t TURN_FLOOR = 130;       // 4WD: if the inner wheel stops/reverses, outer gets >= this.
const uint16_t SPEED_RAMP_MS = 500;   // Soft start: 0 -> BASE_SPEED over this time.
const uint16_t START_DELAY_MS = 1000; // After the GO press, time to take your hand away (0 = none).

// ---- Sharp (90 deg) corners and lost line ----
const int16_t CORNER_SPEED = 50;          // Forward speed while ONE outermost sensor sees the line.
const uint16_t EDGE_MEMORY_MS = 300;      // Remember which edge sensor saw the line this long.
const int16_t LOST_LINE_TURN_SPEED = 130; // Pivot speed (one side back, one forward) when lost.
const int16_t RECOVER_ERROR = 1500;       // Keep pivoting until the line is this close to center.
const uint32_t LOST_TIMEOUT_MS = 3000;    // Stop if the line is not found (0 = pivot forever).

// ---- Track features ----
// Dashed line / small breaks: line lost while CENTERED (not at a corner) -> keep going
// straight this long before searching.
const uint16_t GAP_MS = 500;
const int16_t GAP_CENTER_ERROR = 1000;    // "centered" = within one sensor spacing.
// End of the track: if a centered gap lasts longer than GAP_MS the line has ended -> stop.
const bool STOP_AT_LINE_END = true;
// Y split (entry of the teardrop loop): with two lines in view, keep the one closest to
// where the line was; if both are equally close, take this side (-1 = left, +1 = right).
const int8_t BRANCH_PREFERENCE = -1;

// ---- Debug ----
const bool SERIAL_DEBUG = false; // true: print sensors 10x/s on Serial Monitor (115200) when stopped.

// ============================ END SETTINGS ============================

static_assert(TEST_MODE <= 2, "TEST_MODE must be 0, 1 or 2");

const int16_t CENTER = (N - 1) * 1000 / 2; // 2500 with 6 sensors, 3500 with 8
const uint16_t EDGE_MEMORY_LOOPS = EDGE_MEMORY_MS / CONTROL_PERIOD_MS;
const uint16_t RAMP_LOOPS = SPEED_RAMP_MS / CONTROL_PERIOD_MS > 0 ? SPEED_RAMP_MS / CONTROL_PERIOD_MS : 1;

enum class Mode : uint8_t { WaitScan, Calibrating, Ready, Arming, Running };

int16_t tileValue[N], tapeValue[N];
int16_t raw[N], value[N];
int16_t calMin[N], calMax[N];

Mode mode = Mode::WaitScan;
uint8_t stopCode = 0;
uint32_t modeStartMs = 0;
uint32_t lastControlUs = 0;

// PID / recovery state (same as the ESP32 version)
float integral = 0;
int16_t prevError = 0;
int16_t lastLinePosition = CENTER; // where the line was last seen (for Y splits)
bool gapStraight = false;          // lost while centered: driving straight over a gap
bool lineLost = false;  // pivoting to find the line again
int8_t turnDir = 0;     // side the line was last seen on: +1 left, -1 right
uint16_t edgeAge = EDGE_MEMORY_LOOPS;
uint16_t rampLoops = 0;
uint32_t lostSinceMs = 0;

// ------------------------------ Motors ------------------------------

void setMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool reversed, int16_t command) {
  if (reversed) command = -command;
  command = constrain(command, -255, 255);
  if (command == 0) {
    analogWrite(pwmPin, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    return;
  }
  digitalWrite(in1, command > 0 ? HIGH : LOW);
  digitalWrite(in2, command > 0 ? LOW : HIGH);
  analogWrite(pwmPin, command > 0 ? command : -command);
}

// left/right are the robot's own left and right wheels (positive = forward).
void motorDrive(int16_t left, int16_t right) {
  const int16_t a = MOTOR_A_IS_LEFT ? left : right;
  const int16_t b = MOTOR_A_IS_LEFT ? right : left;
  setMotor(MOTOR_A_PWM, MOTOR_A_IN1, MOTOR_A_IN2, MOTOR_A_REVERSED, a);
  setMotor(MOTOR_B_PWM, MOTOR_B_IN1, MOTOR_B_IN2, MOTOR_B_REVERSED, b);
}

void motorStop() { motorDrive(0, 0); }

// ------------------------------ Sensors ------------------------------

// Robot order (0 = leftmost) -> index into SENSOR_PINS / DEFAULT_TILE / DEFAULT_TAPE.
uint8_t sensorIndex(uint8_t i) { return SENSOR_FLIP ? N - 1 - i : i; }

void readCalibrated() {
  for (uint8_t i = 0; i < N; ++i) {
    raw[i] = analogRead(SENSOR_PINS[sensorIndex(i)]);
    const long span = tapeValue[i] - tileValue[i];
    long v = (static_cast<long>(raw[i]) - tileValue[i]) * 1000L / (span > 0 ? span : 1);
    v = constrain(v, 0L, 1000L);  // 0 = lightest seen in the scan, 1000 = darkest
    value[i] = static_cast<int16_t>(FOLLOW_WHITE ? 1000L - v : v);
  }
}

// Returns true if the line is seen. position: 0 (leftmost) .. (N-1)*1000 (rightmost).
// leftEdge/rightEdge: the outermost sensor sees the line.
bool readLine(int16_t& position, bool& leftEdge, bool& rightEdge) {
  readCalibrated();
  uint8_t peak = 0;
  for (uint8_t i = 1; i < N; ++i) {
    if (value[i] > value[peak]) peak = i;
  }
  leftEdge = rightEdge = false;
  if (value[peak] < LINE_SEEN) return false;

  // Grout is lighter than tape: only sensors close to the darkest one count as line.
  const int16_t seen = max(LINE_SEEN, static_cast<int16_t>(value[peak] - PEAK_WINDOW));

  // Separate dark stretches = several lines in view (Y split / merge). Keep the one
  // closest to where the line was; a tie goes to BRANCH_PREFERENCE.
  int8_t first = -1, last = -1;
  long bestDistance = 0x7FFFFFFFL;
  for (int8_t i = 0; i < N; ++i) {
    if (value[i] < seen) continue;
    int8_t j = i;
    while (j + 1 < N && value[j + 1] >= seen) ++j;
    const long middle = (i + j) * 500L;
    long distance = labs(middle - lastLinePosition) * 4;
    // tie-break: slightly favour the preferred side
    distance += BRANCH_PREFERENCE < 0 ? middle / 100 : ((N - 1) * 1000L - middle) / 100;
    if (distance < bestDistance) {
      bestDistance = distance;
      first = i;
      last = j;
    }
    i = j;
  }
  // Edges belong to the chosen line only (another branch at the edge is not a corner).
  leftEdge = first == 0;
  rightEdge = last == N - 1;

  // Weighted position over the chosen dark stretch plus one sensor each side
  // (smooth between sensors). A crossing (all dark) gives the center.
  long weighted = 0, sum = 0;
  for (int8_t i = first - 1; i <= last + 1; ++i) {
    if (i < 0 || i >= N) continue;
    const long w = value[i] - NOISE_FLOOR;
    if (w <= 0) continue;
    weighted += w * (i * 1000L);
    sum += w;
  }
  position = sum > 0 ? static_cast<int16_t>(weighted / sum) : static_cast<int16_t>(first * 1000);
  lastLinePosition = position;
  return true;
}

// ------------------------------ Line following (ESP32 logic) ------------------------------

void pidReset() {
  lastLinePosition = CENTER;
  gapStraight = false;
  integral = 0;
  prevError = 0;
  lineLost = false;
  turnDir = 0;
  edgeAge = EDGE_MEMORY_LOOPS;
  rampLoops = 0;
}

int16_t clampWheel(int16_t v) {
  if (v > MAX_WHEEL_SPEED) return MAX_WHEEL_SPEED;
  if (v < -MAX_REVERSE_SPEED) return -MAX_REVERSE_SPEED;
  return v;
}

void stopWithCode(uint8_t code) {
  motorStop();
  stopCode = code;
  mode = Mode::Ready;
}

void lineFollowStep(uint32_t nowMs) {
  int16_t position = CENTER;
  bool leftEdge, rightEdge;
  const bool seen = readLine(position, leftEdge, rightEdge);

  // > 0: line is left of center, < 0: right of center
  const int16_t error = CENTER - position;

  // An outermost sensor is the earliest and most reliable sign of a sharp corner,
  // so it wins over the error sign for EDGE_MEMORY_MS. Both edges = crossing: ignored.
  const bool corner = seen && (leftEdge != rightEdge);
  if (corner) {
    turnDir = leftEdge ? 1 : -1;
    edgeAge = 0;
  } else if (edgeAge < EDGE_MEMORY_LOOPS) {
    edgeAge++;
  } else if (seen && error != 0) {
    turnDir = error > 0 ? 1 : -1;
  }

  // Line lost, or still recovering: pivot toward the line until it is back near
  // the center. Handing over to the PID as soon as an edge sensor sees it would
  // drive forward off the line again.
  if (!seen && !lineLost) {
    // Just lost it. Centered and no corner seen recently = a gap in the line (dashes,
    // break) or the end of the line: keep straight instead of spinning.
    lostSinceMs = nowMs;
    gapStraight = edgeAge >= EDGE_MEMORY_LOOPS && abs(prevError) <= GAP_CENTER_ERROR;
  }
  if (!seen && gapStraight) {
    if (nowMs - lostSinceMs < GAP_MS) {
      lineLost = true;
      motorDrive(BASE_SPEED, BASE_SPEED);
      return;
    }
    if (STOP_AT_LINE_END) {  // no line after the gap: end of the track
      stopWithCode(0);
      return;
    }
    gapStraight = false;     // otherwise search as usual
  }
  if (seen && gapStraight) {  // line found again after the gap: carry on normally
    gapStraight = false;
    lineLost = false;
    prevError = error;
  }
  if (!seen || (lineLost && abs(error) > RECOVER_ERROR)) {
    if (!lineLost) lostSinceMs = nowMs;
    lineLost = true;
    integral = 0;
    if (LOST_TIMEOUT_MS > 0 && !seen && nowMs - lostSinceMs > LOST_TIMEOUT_MS) {
      stopWithCode(1);
      return;
    }
    if (turnDir >= 0) motorDrive(-LOST_LINE_TURN_SPEED, LOST_LINE_TURN_SPEED);
    else              motorDrive(LOST_LINE_TURN_SPEED, -LOST_LINE_TURN_SPEED);
    return;
  }

  if (lineLost) {  // back on the line: no derivative kick
    lineLost = false;
    prevError = error;
  }

  if (KI > 0) {
    const float limit = MAX_WHEEL_SPEED / KI;
    integral = constrain(integral + error, -limit, limit);
  } else {
    integral = 0;
  }

  const int16_t derivative = error - prevError;
  prevError = error;

  float out = KP * error + KI * integral + KD * derivative;
  out = constrain(out, -510.0f, 510.0f);
  const int16_t turn = static_cast<int16_t>(out);

  // Forward speed: soft start, then slow down the further the line is from center.
  long base = BASE_SPEED;
  if (rampLoops < RAMP_LOOPS) {
    rampLoops++;
    base = static_cast<long>(BASE_SPEED) * rampLoops / RAMP_LOOPS;
  }
  base -= base * CURVE_SLOWDOWN * abs(error) / (100L * CENTER);
  if (corner && base > CORNER_SPEED) base = CORNER_SPEED; // sharp corner ahead: brake early

  // turn > 0 -> turn left: left wheel slower, right wheel faster
  int16_t left = clampWheel(static_cast<int16_t>(base - turn));
  int16_t right = clampWheel(static_cast<int16_t>(base + turn));

  // 4WD turn floor: when the inner wheel stops or reverses, the chassis must skid,
  // so give the outer wheel enough power (both scaled, same turn shape).
  const int16_t outer = max(left, right);
  const int16_t inner = min(left, right);
  if (inner <= 0 && outer > 0 && outer < TURN_FLOOR) {
    left = clampWheel(static_cast<int16_t>(static_cast<long>(left) * TURN_FLOOR / outer));
    right = clampWheel(static_cast<int16_t>(static_cast<long>(right) * TURN_FLOOR / outer));
  }
  motorDrive(left, right);
}

// ------------------------------ Calibration ------------------------------

void startCalibration(uint32_t nowMs) {
  for (uint8_t i = 0; i < N; ++i) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }
  modeStartMs = nowMs;
  mode = Mode::Calibrating;
}

// Noise-robust (same as the ESP32 / Pololu method): take 10 reads and only widen
// the range when all 10 agree.
void calibrationStep() {
  int16_t hi[N], lo[N];
  for (uint8_t i = 0; i < N; ++i) {
    hi[i] = 0;
    lo[i] = 1023;
  }
  for (uint8_t r = 0; r < 10; ++r) {
    for (uint8_t i = 0; i < N; ++i) {
      const int16_t v = analogRead(SENSOR_PINS[sensorIndex(i)]);
      if (v > hi[i]) hi[i] = v;
      if (v < lo[i]) lo[i] = v;
    }
  }
  for (uint8_t i = 0; i < N; ++i) {
    if (lo[i] > calMax[i]) calMax[i] = lo[i];
    if (hi[i] < calMin[i]) calMin[i] = hi[i];
  }
}

void finishCalibration() {
  bool ok = true;
  for (uint8_t i = 0; i < N; ++i) {
    if (calMax[i] - calMin[i] < CALIBRATION_MIN_SPAN) ok = false;
  }
  Serial.print(ok ? F("Scan OK  tile/tape:") : F("Scan too weak, keeping previous values. Seen:"));
  for (uint8_t i = 0; i < N; ++i) {
    Serial.print(' ');
    Serial.print(calMin[i]);
    Serial.print('/');
    Serial.print(calMax[i]);
    if (ok) {
      tileValue[i] = calMin[i];
      tapeValue[i] = calMax[i];
    }
  }
  Serial.println();
}

// ------------------------------ Button / LED ------------------------------

// A press counts only after the button has been seen RELEASED (stable HIGH) first,
// and never in the first 500 ms after power-on. Noise or a pin reading LOW at
// switch-on can therefore never start the scan by itself.
bool buttonPressed(uint32_t nowMs) {
  static bool stable = LOW, lastRead = LOW, armed = false;
  static uint32_t changedMs = 0;
  const bool reading = digitalRead(BUTTON_PIN);
  if (reading != lastRead) {
    lastRead = reading;
    changedMs = nowMs;
  }
  if (nowMs < 500 || nowMs - changedMs < 30 || reading == stable) return false;
  stable = reading;
  if (stable == HIGH) {
    armed = true;  // released: next press is real
    return false;
  }
  if (!armed) return false;
  armed = false;   // one action per press
  return true;
}

void updateLed(uint32_t nowMs) {
  bool on;
  switch (mode) {
    case Mode::WaitScan:    on = (nowMs / 500) % 2; break; // slow blink: press to scan
    case Mode::Calibrating: on = (nowMs / 100) % 2; break; // fast blink: scanning
    case Mode::Arming:      on = (nowMs / 50) % 2; break;  // flicker: hands off
    case Mode::Running:     on = false; break;
    default:
      if (stopCode > 0) {  // N blinks, then a pause
        const uint32_t slot = (nowMs / 250) % (stopCode * 2 + 4);
        on = slot < stopCode * 2U && slot % 2 == 0;
      } else {
        on = true;  // scanned, press to go
      }
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// One line: raw ADC | calibrated 0..1000 (1000 = line) | position + bar. Returns "line seen".
bool printSensors() {
  int16_t position = CENTER;
  bool leftEdge, rightEdge;
  const bool seen = readLine(position, leftEdge, rightEdge);
  Serial.print(F("adc"));
  for (uint8_t i = 0; i < N; ++i) {
    Serial.print(' ');
    Serial.print(raw[i]);
  }
  Serial.print(F(" | cal"));
  for (uint8_t i = 0; i < N; ++i) {
    Serial.print(' ');
    Serial.print(value[i]);
  }
  Serial.print(F(" | pos "));
  if (seen) Serial.print(position);
  else Serial.print(F("none"));
  // Bar: left .. right, # = line position.
  Serial.print(F(" ["));
  const int8_t mark = seen ? static_cast<int8_t>((position * 20L + CENTER) / (2L * CENTER)) : -1; // 0..20
  for (int8_t i = 0; i <= 20; ++i) Serial.print(i == mark ? '#' : (i == 10 ? '|' : '.'));
  Serial.print(']');
  Serial.println(leftEdge && rightEdge ? F(" CROSSING") : leftEdge ? F(" L-edge")
                 : rightEdge ? F(" R-edge") : F(""));
  return seen;
}

void printDebug(uint32_t nowMs) {
  static uint32_t lastPrintMs = 0;
  if (!SERIAL_DEBUG || nowMs - lastPrintMs < 100) return;
  lastPrintMs = nowMs;
  printSensors();
}

// ------------------------------ Test modes ------------------------------

const uint8_t MOTOR_TEST_STEPS = 7;

void motorTestCommand(uint8_t step, int16_t& left, int16_t& right) {
  const int16_t v = MOTOR_TEST_SPEED;
  const int16_t table[MOTOR_TEST_STEPS][2] = {
      {v, 0}, {-v, 0}, {0, v}, {0, -v}, {v, v}, {-v, v}, {v, -v}};
  left = table[step][0];
  right = table[step][1];
}

void printMotorTestStep(uint8_t step) {
  Serial.print(step + 1);
  Serial.print(F("/7  "));
  switch (step) {
    case 0: Serial.println(F("LEFT wheels FORWARD only")); break;
    case 1: Serial.println(F("LEFT wheels BACKWARD only")); break;
    case 2: Serial.println(F("RIGHT wheels FORWARD only")); break;
    case 3: Serial.println(F("RIGHT wheels BACKWARD only")); break;
    case 4: Serial.println(F("BOTH sides FORWARD")); break;
    case 5: Serial.println(F("SPIN LEFT (left back, right forward)")); break;
    default: Serial.println(F("SPIN RIGHT (left forward, right back)")); break;
  }
}

void printMotorTestHelp() {
  const char leftMotor = MOTOR_A_IS_LEFT ? 'A' : 'B';
  const char rightMotor = MOTOR_A_IS_LEFT ? 'B' : 'A';
  Serial.println(F("MOTOR TEST: lift the wheels, press the button. Press again to abort."));
  Serial.print(F("  Left wheels = motor "));
  Serial.print(leftMotor);
  Serial.print(F(", right wheels = motor "));
  Serial.println(rightMotor);
  Serial.println(F("  Wrong SIDE moves      -> flip MOTOR_A_IS_LEFT"));
  Serial.print(F("  Left runs backwards   -> flip MOTOR_"));
  Serial.print(leftMotor);
  Serial.println(F("_REVERSED"));
  Serial.print(F("  Right runs backwards  -> flip MOTOR_"));
  Serial.print(rightMotor);
  Serial.println(F("_REVERSED"));
}

void motorTestLoop(uint32_t nowMs, bool pressed) {
  static bool running = false;
  static uint8_t step = 0;
  static uint32_t stepStartMs = 0;
  const uint16_t PAUSE_MS = 400; // motors off between steps

  if (pressed) {
    if (running) {
      running = false;
      motorStop();
      Serial.println(F("Motor test aborted."));
    } else {
      running = true;
      step = 0;
      stepStartMs = nowMs;
      printMotorTestStep(step);
    }
  }
  if (running && nowMs - stepStartMs >= MOTOR_TEST_STEP_MS + PAUSE_MS) {
    if (++step >= MOTOR_TEST_STEPS) {
      running = false;
      motorStop();
      Serial.println(F("Motor test done. Press to run it again."));
    } else {
      stepStartMs = nowMs;
      printMotorTestStep(step);
    }
  }
  if (running && nowMs - stepStartMs < MOTOR_TEST_STEP_MS) {
    int16_t left, right;
    motorTestCommand(step, left, right);
    motorDrive(left, right);
  } else {
    motorStop();
  }
  digitalWrite(LED_PIN, running ? HIGH : ((nowMs / 500) % 2 ? HIGH : LOW));
}

void sensorTestLoop(uint32_t nowMs, bool pressed) {
  static uint32_t lastPrintMs = 0;
  motorStop();
  if (mode == Mode::Calibrating) {
    calibrationStep();
    if (nowMs - modeStartMs >= SCAN_MS) {
      finishCalibration();
      mode = Mode::Ready;
    }
    digitalWrite(LED_PIN, (nowMs / 100) % 2 ? HIGH : LOW);
    return;
  }
  if (pressed) {
    Serial.println(F("Scanning: slide the sensors across the line..."));
    startCalibration(nowMs);
    return;
  }
  if (nowMs - lastPrintMs < 100) return;
  lastPrintMs = nowMs;
  digitalWrite(LED_PIN, printSensors() ? HIGH : LOW);
}

// ------------------------------ Main ------------------------------

void setup() {
  pinMode(MOTOR_A_PWM, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_PWM, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT);
  pinMode(MOTOR_B_IN2, OUTPUT);
  motorStop();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  for (uint8_t i = 0; i < N; ++i) {
    tileValue[i] = DEFAULT_TILE[sensorIndex(i)];
    tapeValue[i] = DEFAULT_TAPE[sensorIndex(i)];
  }
  Serial.begin(115200);
  if (TEST_MODE == 1) {
    printMotorTestHelp();
  } else if (TEST_MODE == 2) {
    Serial.println(F("SENSOR TEST: motors off. adc = raw, cal = 0 floor..1000 line."));
    Serial.println(F("  Using stored values; press the button to scan."));
    Serial.println(F("  Line under the LEFT side must show # on the LEFT, else flip SENSOR_FLIP."));
  } else {
    Serial.println(F("Line follower: press the button to scan."));
  }
}

void startRunning() {
  stopCode = 0;
  pidReset();
  lastControlUs = micros();
  mode = Mode::Running;
}

void loop() {
  const uint32_t nowMs = millis();
  const bool pressed = buttonPressed(nowMs);

  if (TEST_MODE == 1) {
    motorTestLoop(nowMs, pressed);
    return;
  }
  if (TEST_MODE == 2) {
    sensorTestLoop(nowMs, pressed);
    return;
  }

  if (pressed) {
    switch (mode) {
      case Mode::WaitScan:
        stopCode = 0;
        startCalibration(nowMs);  // press 1: scan for SCAN_MS
        break;
      case Mode::Ready:
        stopCode = 0;             // press 2: go (after the hands-off delay)
        modeStartMs = nowMs;
        if (START_DELAY_MS > 0) mode = Mode::Arming;
        else startRunning();
        break;
      case Mode::Arming:          // press during the delay: cancel
      case Mode::Running:         // stop
        motorStop();
        mode = Mode::Ready;
        break;
      default:                    // pressing during the scan does nothing
        break;
    }
  }

  switch (mode) {
    case Mode::Calibrating:
      calibrationStep();
      if (nowMs - modeStartMs >= SCAN_MS) {
        finishCalibration();
        mode = Mode::Ready;
      }
      break;
    case Mode::Arming:
      if (nowMs - modeStartMs >= START_DELAY_MS) startRunning();
      break;
    case Mode::Running: {
      // Fixed-rate control loop (the D term depends on a constant period).
      const uint32_t nowUs = micros();
      if (nowUs - lastControlUs >= CONTROL_PERIOD_MS * 1000UL) {
        lastControlUs += CONTROL_PERIOD_MS * 1000UL;
        if (nowUs - lastControlUs > CONTROL_PERIOD_MS * 1000UL) lastControlUs = nowUs; // fell behind
        lineFollowStep(nowMs);
      }
      break;
    }
    default:
      printDebug(nowMs);
      break;
  }
  updateLed(nowMs);
}
