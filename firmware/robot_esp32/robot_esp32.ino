/*
 * ENISO Gesture Robot - ESP32 firmware
 * ------------------------------------
 * Talks to the PC app over Bluetooth Classic (SPP), device name "eniso team".
 *
 * 1) OLD single-letter commands still work (phone RC apps keep working):
 *      F B L R G I H J  -> move,  any other letter (e.g. 'S') -> stop
 *      '0'..'9'         -> speed (x25 PWM), 'q' -> full speed (255)
 *
 * 2) NEW line commands (start with '#', end with '\n') used by the PC app:
 *      #PING                 -> replies "PONG gyro=1" (or gyro=0)
 *      #CLR                  -> clear the planned route
 *      #ADD A <deg>          -> turn to ABSOLUTE heading (0 = heading at #RUN, + = left)
 *      #ADD T <deg>          -> turn relative (+ = left / counter-clockwise)
 *      #ADD D <cm>           -> drive straight <cm> (negative = backwards), heading is held
 *      #ADD W <ms>           -> wait (the X marks = 30000 ms)
 *      #RUN                  -> start the route; this point becomes "home"
 *      #STOP                 -> emergency stop: motors off, route cancelled
 *      #HOME                 -> drive back along the exact path it came from, then face
 *                               the start direction again
 *      #SPD <pwm>            -> speed used for routes (0..255)
 *      #CAL <cm_per_s> <deg_per_s> <trimL> <trimR>   -> calibration from the PC
 *      #WD <ms>              -> manual-mode watchdog: stop if no command for <ms> (0 = off)
 *    Replies: OK, STEP <i>, DONE, ABORTED, HOME_START, HOME_DONE, ERR <text>
 *
 * Drift correction ("a straight line must stay straight"):
 *   - With an MPU6050 gyro (SDA=21, SCL=22, VCC=3.3V, GND) the robot measures its
 *     heading continuously: it HOLDS the heading while driving and turns to ABSOLUTE
 *     headings, so errors do not add up from one segment to the next.
 *   - Without the gyro it falls back to timing + left/right trim (set by calibrate.py).
 */

#include <BluetoothSerial.h>
#include <Wire.h>

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run make menuconfig to and enable it
#endif
#if !defined(CONFIG_BT_SPP_ENABLED)
#error Serial Port Profile for Bluetooth is not available or not enabled. It is only available for the ESP32 chip.
#endif

BluetoothSerial BTSerial;

// ----------------------------------------------------------------- pins
// NOTE: the original code had EN2 = 26 AND RPWM2 = 26 (same pin twice).
// The EN pins were never used, so they are left alone here. If your BTS7960
// R_EN/L_EN pins are wired to the ESP32 (not to 5V), set USE_EN_PINS to 1 and
// put them on free pins (e.g. 25 and 33).
#define USE_EN_PINS 0
const int EN1 = 25;
const int EN2 = 33;

const int RPWM1_OUTPUT = 12;   // motor 1 = RIGHT side (from your LEFT()/RIGHT() functions)
const int LPWM1_OUTPUT = 14;
const int RPWM2_OUTPUT = 26;   // motor 2 = LEFT side
const int LPWM2_OUTPUT = 27;

// If "turn left" makes the robot turn right, flip this to -1.
const int TURN_SIGN = 1;
// If the gyro says the robot turns the wrong way, flip this to -1.
const float GYRO_SIGN = 1.0;

// ----------------------------------------------------------------- calibration (defaults, PC can override with #CAL)
float CM_PER_SEC  = 40.0;   // straight speed at routeSpeed (measure with calibrate.py)
float DEG_PER_SEC = 180.0;  // spin speed at turnSpeed (only used without gyro)
float TRIM_L = 1.0;         // multiply left motor PWM (fix drift without gyro)
float TRIM_R = 1.0;         // multiply right motor PWM
int   routeSpeed = 160;     // PWM for route driving
int   turnSpeed  = 140;     // PWM for spinning on the spot
int   minTurnPwm = 90;      // minimum PWM that still makes the robot spin
const float KP_HEADING = 4.0;   // PWM per degree of heading error while driving
const float TURN_TOL   = 2.5;   // degrees

// ----------------------------------------------------------------- manual (legacy) state
char command;
int vitesse = 200;
unsigned long lastManualCmd = 0;
unsigned long watchdogMs = 0;
bool manualMoving = false;

// ----------------------------------------------------------------- gyro
bool hasGyro = false;
const uint8_t MPU = 0x68;
float gyroBias = 0;
float heading = 0;           // degrees, + = left (CCW), relative to boot / #RUN
unsigned long lastGyroUs = 0;

// ----------------------------------------------------------------- route queue
struct Step { char type; float val; };
const int MAX_STEPS = 300;
Step queue_[MAX_STEPS];
int queueLen = 0;
int stepIdx = 0;

// history of what was REALLY driven (for going home): heading + signed distance
struct Leg { float hdg; float cm; };
const int MAX_LEGS = 300;
Leg legs[MAX_LEGS];
int legCount = 0;

enum RunState { IDLE, RUNNING };
RunState state = IDLE;
bool homing = false;
bool stepStarted = false;
unsigned long stepStartMs = 0;
unsigned long stepDurMs = 0;
float targetHeading = 0;     // the heading the robot SHOULD have (absolute)
int turnTries = 0;
unsigned long settleUntil = 0;

String lineBuf;
bool inLine = false;

// =================================================================== motors
void rawMotor(int pinFwd, int pinBack, int v) {
  v = constrain(v, -255, 255);
  if (v >= 0) { analogWrite(pinBack, 0); analogWrite(pinFwd, v); }
  else        { analogWrite(pinFwd, 0);  analogWrite(pinBack, -v); }
}
// signed PWM for each side, + = forward
void setMotors(int left, int right) {
  rawMotor(LPWM2_OUTPUT, RPWM2_OUTPUT, (int)(left * TRIM_L));
  rawMotor(LPWM1_OUTPUT, RPWM1_OUTPUT, (int)(right * TRIM_R));
}
void stopMotor() {
  analogWrite(RPWM1_OUTPUT, 0); analogWrite(LPWM1_OUTPUT, 0);
  analogWrite(RPWM2_OUTPUT, 0); analogWrite(LPWM2_OUTPUT, 0);
}
// + = spin left (CCW)
void spin(int pwm) { setMotors(-pwm * TURN_SIGN, pwm * TURN_SIGN); }

// legacy moves (same behaviour as the original code)
void FWD(int s)        { setMotors(s, s); }
void BACK(int s)       { setMotors(-s, -s); }
void LEFT(int s)       { spin(s); }
void RIGHT(int s)      { spin(-s); }
void UP_LEFT(int s)    { setMotors(0, s); }
void UP_RIGHT(int s)   { setMotors(s, 0); }
void DOWN_LEFT(int s)  { setMotors(0, -s); }
void DOWN_RIGHT(int s) { setMotors(-s, 0); }

// =================================================================== gyro
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
float readGyroZRaw() {
  Wire.beginTransmission(MPU); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return 0;
  Wire.requestFrom((int)MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v / 131.0;   // deg/s at +-250 dps
}
void gyroInit() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.beginTransmission(MPU);
  hasGyro = (Wire.endTransmission() == 0);
  if (!hasGyro) { Serial.println("No MPU6050 found -> timing mode"); return; }
  mpuWrite(0x6B, 0x00);  // wake up
  mpuWrite(0x1B, 0x00);  // +-250 dps
  mpuWrite(0x1A, 0x03);  // low-pass filter ~44 Hz
  delay(100);
  float sum = 0;          // keep the robot still while booting!
  for (int i = 0; i < 400; i++) { sum += readGyroZRaw(); delay(3); }
  gyroBias = sum / 400.0;
  lastGyroUs = micros();
  Serial.printf("MPU6050 ok, bias %.3f\n", gyroBias);
}
void updateHeading() {
  if (!hasGyro) return;
  unsigned long now = micros();
  float dt = (now - lastGyroUs) / 1e6;
  lastGyroUs = now;
  float rate = (readGyroZRaw() - gyroBias) * GYRO_SIGN;
  if (fabs(rate) < 0.3) rate = 0;   // dead band against slow drift
  heading += rate * dt;
}
float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// =================================================================== route execution
void reply(const String &s) { BTSerial.println(s); Serial.println(s); }

void logLeg(float hdg, float cm) {
  if (homing || fabs(cm) < 0.5) return;
  if (legCount < MAX_LEGS) legs[legCount++] = { hdg, cm };
}

void abortRoute(bool logPartial) {
  if (state == RUNNING && stepIdx < queueLen && stepStarted && logPartial) {
    Step &s = queue_[stepIdx];
    float frac = min(1.0f, (millis() - stepStartMs) / (float)max(1UL, stepDurMs));
    if (s.type == 'D') {
      logLeg(targetHeading, s.val * frac);
    } else if ((s.type == 'A' || s.type == 'T') && !hasGyro) {
      // estimate how far the timed spin got before the stop
      float err = wrap180(targetHeading - heading);
      heading = wrap180(heading + err * frac);
    }
  }
  if (!hasGyro) targetHeading = heading;
  stopMotor();
  state = IDLE;
  queueLen = 0; stepIdx = 0; stepStarted = false;
  homing = false;
}

void startRun() {
  if (queueLen == 0) { reply("ERR empty"); return; }
  heading = 0; targetHeading = 0;       // this direction = 0 degrees
  legCount = 0;                          // this position = home
  stepIdx = 0; stepStarted = false; homing = false;
  manualMoving = false;
  state = RUNNING;
  reply("STEP 0");
}

void startHome() {
  abortRoute(true);
  int n = legCount;                      // includes the partial leg
  queueLen = 0;
  for (int i = n - 1; i >= 0 && queueLen < MAX_STEPS - 2; i--) {
    // undo leg i: move the opposite way, always driving forwards
    float h = legs[i].cm > 0 ? legs[i].hdg + 180 : legs[i].hdg;
    queue_[queueLen++] = { 'A', wrap180(h) };
    queue_[queueLen++] = { 'D', fabs(legs[i].cm) };
  }
  if (queueLen < MAX_STEPS) queue_[queueLen++] = { 'A', 0 };   // face start direction
  legCount = 0;
  stepIdx = 0; stepStarted = false;
  homing = true;
  state = RUNNING;
  reply("HOME_START");
}

void finishStep() {
  stopMotor();
  stepIdx++;
  stepStarted = false;
  if (stepIdx >= queueLen) {
    state = IDLE;
    queueLen = 0;
    reply(homing ? "HOME_DONE" : "DONE");
    homing = false;
  } else {
    reply("STEP " + String(stepIdx));
  }
}

// returns true when the turn towards targetHeading is finished
bool doTurn() {
  unsigned long now = millis();
  if (!hasGyro) {
    if (now - stepStartMs >= stepDurMs) { heading = targetHeading; return true; }
    float err = wrap180(targetHeading - heading);
    spin(err >= 0 ? turnSpeed : -turnSpeed);
    // heading estimate is set when the timed spin ends
    return false;
  }
  if (now < settleUntil) { stopMotor(); return false; }
  float err = wrap180(targetHeading - heading);
  if (fabsf(err) < TURN_TOL) {
    stopMotor();
    if (turnTries >= 2) return true;     // stayed on target after settling
    turnTries++;
    settleUntil = now + 150;             // let it settle, then re-check overshoot
    return false;
  }
  if (now - stepStartMs > 8000) return true;   // safety timeout
  int pwm = (int)(turnSpeed * min(1.0f, fabsf(err) / 35.0f));
  pwm = max(pwm, minTurnPwm);
  spin(err > 0 ? pwm : -pwm);
  return false;
}

void runStep() {
  Step &s = queue_[stepIdx];
  unsigned long now = millis();

  if (!stepStarted) {
    stepStarted = true;
    stepStartMs = now;
    turnTries = 0;
    settleUntil = 0;
    if (s.type == 'A' || s.type == 'T') {
      targetHeading = (s.type == 'A') ? s.val : targetHeading + s.val;
      targetHeading = wrap180(targetHeading);
      float err = wrap180(targetHeading - heading);
      stepDurMs = (unsigned long)(fabs(err) / DEG_PER_SEC * 1000.0);
      if (fabs(err) < 1.0) { heading = hasGyro ? heading : targetHeading; finishStep(); return; }
    } else if (s.type == 'D') {
      stepDurMs = (unsigned long)(fabs(s.val) / CM_PER_SEC * 1000.0);
    } else if (s.type == 'W') {
      stepDurMs = (unsigned long)s.val;
      stopMotor();
    }
  }

  switch (s.type) {
    case 'A':
    case 'T':
      if (doTurn()) finishStep();
      break;

    case 'D': {
      unsigned long t = now - stepStartMs;
      if (t >= stepDurMs) { logLeg(targetHeading, s.val); finishStep(); break; }
      int dir = s.val >= 0 ? 1 : -1;
      // soft start and soft stop -> less wheel slip -> more exact distance
      float ramp = min(1.0f, min(t / 250.0f, (stepDurMs - t) / 150.0f));
      int base = (int)(routeSpeed * max(0.45f, ramp)) * dir;
      int corr = 0;
      if (hasGyro) corr = (int)constrain(KP_HEADING * wrap180(targetHeading - heading), -70, 70);
      // heading too far left (err<0) -> corr<0 -> left wheel faster, right slower
      setMotors(base - corr * TURN_SIGN, base + corr * TURN_SIGN);
      break;
    }

    case 'W':
      if (now - stepStartMs >= stepDurMs) finishStep();
      break;

    default:
      finishStep();
  }
}

// =================================================================== commands
void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  // split into words
  String w[6]; int n = 0;
  int start = 0;
  for (int i = 0; i <= (int)line.length() && n < 6; i++) {
    if (i == (int)line.length() || line[i] == ' ') {
      if (i > start) w[n++] = line.substring(start, i);
      start = i + 1;
    }
  }
  String c = w[0]; c.toUpperCase();

  if (c == "PING")      reply(String("PONG gyro=") + (hasGyro ? "1" : "0"));
  else if (c == "CLR")  { if (state == IDLE) { queueLen = 0; reply("OK"); } else reply("ERR busy"); }
  else if (c == "ADD" && n >= 3) {
    if (state != IDLE) { reply("ERR busy"); return; }
    if (queueLen >= MAX_STEPS) { reply("ERR full"); return; }
    char t = toupper(w[1][0]);
    queue_[queueLen++] = { t, w[2].toFloat() };
    reply("OK");
  }
  else if (c == "RUN")  startRun();
  else if (c == "STOP") { abortRoute(true); manualMoving = false; reply("ABORTED"); }
  else if (c == "HOME") startHome();
  else if (c == "SPD" && n >= 2) { routeSpeed = constrain(w[1].toInt(), 60, 255); reply("OK"); }
  else if (c == "WD" && n >= 2)  { watchdogMs = w[1].toInt(); reply("OK"); }
  else if (c == "CAL" && n >= 5) {
    CM_PER_SEC = w[1].toFloat(); DEG_PER_SEC = w[2].toFloat();
    TRIM_L = w[3].toFloat();     TRIM_R = w[4].toFloat();
    reply("OK");
  }
  else reply("ERR unknown");
}

void handleLegacy(char cmd) {
  if (state == RUNNING) {
    // any legacy STOP letter during a route = emergency stop
    if (!(cmd >= '0' && cmd <= '9') && cmd != 'q' && cmd != 'F' && cmd != 'B' &&
        cmd != 'L' && cmd != 'R' && cmd != 'G' && cmd != 'I' && cmd != 'H' && cmd != 'J' &&
        cmd != '\r' && cmd != '\n') {
      abortRoute(true); reply("ABORTED");
    }
    return;   // ignore driving letters while a route runs
  }
  lastManualCmd = millis();
  manualMoving = true;
  if (cmd == 'F') FWD(vitesse);
  else if (cmd == 'B') BACK(vitesse);
  else if (cmd == 'R') RIGHT(vitesse);
  else if (cmd == 'L') LEFT(vitesse);
  else if (cmd == 'G') UP_LEFT(vitesse);
  else if (cmd == 'I') UP_RIGHT(vitesse);
  else if (cmd == 'H') DOWN_LEFT(vitesse);
  else if (cmd == 'J') DOWN_RIGHT(vitesse);
  else if (cmd >= '0' && cmd <= '9') { vitesse = (cmd - '0') * 25; manualMoving = false; }
  else if (cmd == 'q') { vitesse = 255; manualMoving = false; }
  else if (cmd == '\r' || cmd == '\n') { manualMoving = false; }
  else { stopMotor(); manualMoving = false; }
}

void readInput(Stream &in) {
  while (in.available()) {
    char ch = in.read();
    if (inLine) {
      if (ch == '\n' || ch == '\r') { inLine = false; handleLine(lineBuf); lineBuf = ""; }
      else if (lineBuf.length() < 60) lineBuf += ch;
    } else if (ch == '#') {
      inLine = true; lineBuf = "";
    } else {
      handleLegacy(ch);
    }
  }
}

// =================================================================== setup / loop
void setup() {
  pinMode(RPWM1_OUTPUT, OUTPUT);
  pinMode(LPWM1_OUTPUT, OUTPUT);
  pinMode(RPWM2_OUTPUT, OUTPUT);
  pinMode(LPWM2_OUTPUT, OUTPUT);
#if USE_EN_PINS
  pinMode(EN1, OUTPUT); pinMode(EN2, OUTPUT);
  digitalWrite(EN1, HIGH); digitalWrite(EN2, HIGH);
#endif
  stopMotor();

  Serial.begin(115200);
  gyroInit();
  BTSerial.begin("eniso team");
  Serial.println("Bluetooth started. Waiting for connection...");
}

void loop() {
  updateHeading();
  readInput(BTSerial);
  readInput(Serial);           // you can also type commands in the Serial Monitor

  if (state == RUNNING) runStep();

  // safety: if the PC stops sending manual commands (crash, lost hand), stop
  if (state == IDLE && manualMoving && watchdogMs > 0 && millis() - lastManualCmd > watchdogMs) {
    stopMotor();
    manualMoving = false;
  }
}
