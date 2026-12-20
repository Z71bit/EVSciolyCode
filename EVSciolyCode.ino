// EV - Science Olympiad 2027 (Electric Vehicle C)
// Drive -> slow gently before bottle -> creep in -> push past Bottle Line ->
// slow with bottle on pusher -> stop -> reverse rear MP onto Target -> hold.
//
// LED (pin 13):
//   fast blink at power-up = gyro problem / car moved during calibration
//   3 slow blinks at power-up = can't finish in Target Time (no delay - raise speeds)
//   solid = ready   off = running   slow blink = done
//   SOLID right after a run = Arduino reset mid-run -> lower BRAKE_PWM
//
// RUN REPORT: plug in USB, open Serial Monitor at 115200 (resets the Arduino).
//   Prints the plan + last run. Compare "car thinks" numbers with your tape.
//
// Wiring: L298N ENA 9, IN1 8, IN2 7, ENB 10, IN3 11, IN4 12
//         Encoders Left A/B = D2/D4, Right A/B = D3/D5
//         MPU6050 SDA A4, SCL A5    Button D6 to GND
// Motors: Pololu 37D 6.25:1, 64 CPR encoders -> 400 counts per wheel rev

#include <Wire.h>
#include <EEPROM.h>


// 1. EVENT DAY - posted values
const float TARGET_DISTANCE_M = 8.30;  // Start -> Target (5.00 - 9.00 m)
const float BOTTLE_LINE_M     = 2.30;  // Target -> Bottle Line (1.00 - 3.00 m)
const float TARGET_TIME_S     = 14.5;  // Target Time (10.0 - 20.0 s)
const float BOTTLE_START_M    = 3.0;   // bottle from Start: Regionals 2.0, States 3.0, Nationals 4.0


// 2. ADJUST BETWEEN RUNS - ADD the fix to the current value
//    Average 3 unchanged runs, then trim by the average.
const float STOP_TRIM_CM   = 2.0;  // rear MP X cm PAST Target -> +X, SHORT -> -X
const float BOTTLE_TRIM_CM = -2.0; // bottle X cm too FAR -> -X, too SHORT -> +X
const float TIME_TRIM_S    = -2.0; // run X s too LONG -> -X, too SHORT -> +X
const float AIM_TRIM_DEG   = 0.0;  // ended LEFT -> +, RIGHT -> -
                                   // deg = 57.3 x (cm off center) / (cm traveled)


// 3. RUN STYLE
const float CRUISE_CMS    = 200.0;  // speed to the bottle
const float APPROACH_DECEL_CMS2 = 180.0; // slowdown rate for bottle; lower if still fast at bottle
const float CREEP_BEFORE_CM = 10.0; // reach creep speed this far before bottle; raise if it bumps hard
const int   APPROACH_BRAKE_PWM = 100; // max brake while slowing; lower if skidding
const int   CREEP_BRAKE_PWM = 0;    // brake near creep speed (0 = coast); raise if creeping too fast
const int   CREEP_PWM_MIN = 215;    // drive power while creeping; raise if it stalls
const float CONTACT_CMS   = 25.0;   // speed touching bottle (lower if it tips)
const float PUSH_CMS      = 150.0;  // pushing speed (lower if it tips)
const unsigned long PUSH_ACCEL_MS = 600; // creep -> push ramp (higher = gentler)
const float REV_CMS       = 140.0;  // top reverse speed
const float BOTTLE_PAST_LINE_CM = 3.0; // aim bottle near side this far past line
const float DROP_DECEL_CMS2 = 90.0; // slowdown with bottle; lower if bottle leaves pusher
const float DROP_END_CMS    = 15.0; // speed just before final stop
const int   DROP_BRAKE_PWM  = 60;   // max brake with bottle; lower if bottle leaves, raise if overshoots


// 4. CAR SETUP
const float CONTACT_CM     = 54.93; // rear MP tip -> inside back of pusher
const float WHEEL_DIAM_CM  = 7.3;   // new = old x (actual / intended distance)
const float STEER_STRENGTH = 40.0;  // raise = straighter, lower if it weaves


// 5. BRAKING
const int   BRAKE_PWM = 150;              // braking strength 0-255
const unsigned long BRAKE_RAMP_MS = 150;  // brake ramp-up time
const float FWD_BRAKE_EARLY_CM  = 36.0;   // forward: brake this far early...
const float FWD_BRAKE_TUNED_CMS = 120.0;  // ...at this speed (scales with speed^2)
const float REV_BRAKE_EARLY_CM  = 17.5;   // reverse: brake this far early...
const float REV_BRAKE_TUNED_CMS = 80.0;   // ...at this speed


// Below here: no need to change for a tournament

// Derived
const float TARGET_CM       = TARGET_DISTANCE_M * 100.0;
const float BOTTLE_LINE_CM  = BOTTLE_LINE_M * 100.0;
const float BOTTLE_START_CM = BOTTLE_START_M * 100.0;
const float BOTTLE_RADIUS_CM = 3.5;
// Forward stop for rear MP (bottle near side = rear MP + CONTACT_CM)
const float FWD_GOAL_CM = TARGET_CM + BOTTLE_LINE_CM + BOTTLE_PAST_LINE_CM
                        + BOTTLE_TRIM_CM - CONTACT_CM;

// Bottle approach
const float PUSH_START_CM = 3.0;    // speed up this far after contact
const unsigned long APPROACH_MAX_MS = 4000; // max creep time before pushing
const float APPROACH_LAG_S = 0.08;  // sensor + motor lag

// Rear-MP positions from Start
const float CONTACT_MP_CM = BOTTLE_START_CM - BOTTLE_RADIUS_CM - CONTACT_CM; // touch bottle
const float CRAWL_AT_CM   = CONTACT_MP_CM - CREEP_BEFORE_CM;                // creep speed
const float SLOW_AT_CM    = CRAWL_AT_CM
                          - (CRUISE_CMS * CRUISE_CMS - CONTACT_CMS * CONTACT_CMS)
                            / (2.0 * APPROACH_DECEL_CMS2);                   // start slowing
const float PUSH_AT_CM    = CONTACT_MP_CM + PUSH_START_CM;                  // start pushing

// Reverse
const float REV_MIN_CMS    = 40.0;  // slowest reverse (raise if it stalls)
const float REV_MARGIN     = 0.7;   // fraction of distance left used for slowing
const int   REV_KICK_SPEED = 220;   // reverse start kick
const unsigned long LEG_PAUSE_MS = 300; // pause between legs (< 3 s)

// Active braking
const float ACTIVE_BRAKE_TO_CMS = 15.0;
const unsigned long ACTIVE_BRAKE_MAX_MS = 1200;

// Time estimate
const float START_LOSS_S = 0.15;    // per leg
const float STOP_LOSS_S  = 0.25;    // per leg

// Gyro calibration
const unsigned long RECAL_SETTLE_MS = 300;
const int RECAL_SAMPLES = 300;
const unsigned long RECAL_MIN_MS = 1150;
const float CAL_MAX_STD = 15.0;

// Start
const int KICK_SPEED = 255;
const unsigned long KICK_MS = 150;

// Stopping
const float STOPPED_CMS = 1.0;
const unsigned long STOP_SETTLE_MS = 100;
const unsigned long STOP_MAX_MS = 3000;

// Speed controller
const int   TRACK_PWM_MIN = 180;
const float TRACK_KP = 6.0;
const float BRAKE_KP = 10.0;
const float FULL_BRAKE_CMS = 15.0;
const float BRAKE_DEADBAND_CMS = 2.0;
const float STALL_CMS = 5.0;
const int   STALL_PWM = 245;
const float LOOKAHEAD_S = 0.03;

// Pins
const int ENA = 9, IN1 = 8, IN2 = 7;     // left motor
const int ENB = 10, IN3 = 11, IN4 = 12;  // right motor
const int BUTTON = 6;
const int ENC_LA = 2, ENC_RA = 3, ENC_LB = 4, ENC_RB = 5;
const int I2C_SDA = A4, I2C_SCL = A5;
const int LED = 13;

// Steering
const float STEER_SIGN = 1.0;
const float GYRO_SIGN  = 1.0;   // verified
const float KP = 20.0 * STEER_STRENGTH;
const float KI = 4.0 * STEER_STRENGTH;
const float KD = 1.2 * STEER_STRENGTH;
const float KY = 2.5 * STEER_STRENGTH;
const float MAX_CORR = 200;
const float MAX_TARGET_DEG = 25.0;
const int   MIN_SIDE_SPEED = 60;

const unsigned long MAX_LEG_MS = 20000;

// Distance calibration
const float GEAR_RATIO = 6.25;
const float COUNTS_PER_WHEEL_REV = 64.0 * GEAR_RATIO;   // 400
const float COUNTS_PER_CM = COUNTS_PER_WHEEL_REV / (PI * WHEEL_DIAM_CM);


// State
uint8_t mpuAddr = 0x68;
int i2cFails = 0;

volatile long leftCount = 0, rightCount = 0;
volatile uint8_t lastPortD = 0;
float heading = 0, gyroRate = 0, gyroBias = 0, lastDt = 0;
unsigned long lastMicros = 0;
float sideCm = 0, headingInt = 0, lastDistCm = 0;

const int SPD_N = 6;
float spdD[SPD_N];
unsigned long spdT[SPD_N];
int spdIdx = 0;
unsigned long spdLast = 0;
float speedCms = 0;

unsigned long startDelayMs = 0;
bool tooSlow = false;

// Run report (EEPROM, printed at next reset)
struct RunLog {
  uint16_t magic;
  float crawlV;       // speed at creep point
  float contactV;     // speed at bottle contact
  float fwdGoal;      // forward goal (cm)
  float fwdActual;    // forward counted (cm)
  float revGoal;
  float revActual;
  float bottlePast;   // bottle near side past line (estimated)
  float targetMiss;   // rear MP vs Target (+ = bottle side)
  float runS;
};
const uint16_t LOG_MAGIC = 0xE27B;
RunLog runLog;


// Encoders
void leftA_ISR() {
  uint8_t p = PIND;
  leftCount += ((bool)(p & 0x04) != (bool)(p & 0x10)) ? 1 : -1;
}
void rightA_ISR() {
  uint8_t p = PIND;
  rightCount += ((bool)(p & 0x08) != (bool)(p & 0x20)) ? 1 : -1;
}
ISR(PCINT2_vect) {
  uint8_t p = PIND;
  uint8_t ch = p ^ lastPortD;
  lastPortD = p;
  if (ch & 0x10) leftCount  += ((bool)(p & 0x04) == (bool)(p & 0x10)) ? 1 : -1;
  if (ch & 0x20) rightCount += ((bool)(p & 0x08) == (bool)(p & 0x20)) ? 1 : -1;
}


// Motors (verified)
void setLeft(int pwm) {
  digitalWrite(IN1, pwm >= 0 ? HIGH : LOW);
  digitalWrite(IN2, pwm >= 0 ? LOW : HIGH);
  analogWrite(ENA, abs(pwm));
}
void setRight(int pwm) {
  digitalWrite(IN3, pwm >= 0 ? HIGH : LOW);
  digitalWrite(IN4, pwm >= 0 ? LOW : HIGH);
  analogWrite(ENB, abs(pwm));
}
void holdBrake() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH); analogWrite(ENA, 255);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH); analogWrite(ENB, 255);
}
void reverseBrake(int pwm, int dir) {
  setLeft(-dir * pwm);
  setRight(-dir * pwm);
}
void stopBoth() { analogWrite(ENA, 0); analogWrite(ENB, 0); }


// I2C / gyro
void i2cBusRecover() {
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, INPUT_PULLUP);
  delay(2);
  if (digitalRead(I2C_SDA) == HIGH) return;
  for (int i = 0; i < 16 && digitalRead(I2C_SDA) == LOW; i++) {
    pinMode(I2C_SCL, OUTPUT); digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(10);
    pinMode(I2C_SCL, INPUT_PULLUP);
    delayMicroseconds(10);
  }
  pinMode(I2C_SDA, OUTPUT); digitalWrite(I2C_SDA, LOW);
  delayMicroseconds(10);
  pinMode(I2C_SDA, INPUT_PULLUP);
  delayMicroseconds(10);
}

void startI2C() {
  i2cBusRecover();
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
}

bool probeMPU(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  Wire.read();
  return true;
}

void blinkFast(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED, HIGH); delay(100);
    digitalWrite(LED, LOW);  delay(100);
  }
}

void blinkSlow(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED, HIGH); delay(400);
    digitalWrite(LED, LOW);  delay(400);
  }
}

void findMPU() {
  while (true) {
    if (probeMPU(0x68)) { mpuAddr = 0x68; return; }
    if (probeMPU(0x69)) { mpuAddr = 0x69; return; }
    blinkFast(5);
    Wire.end();
    startI2C();
  }
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

void setupMPU() {
  writeReg(0x6B, 0);   // wake
  delay(50);
  writeReg(0x1A, 3);   // low-pass ~44 Hz
  writeReg(0x1B, 0);   // +-250 deg/s
}

int16_t readGyroZ(bool &ok) {
  ok = false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(mpuAddr, (uint8_t)2) != 2) return 0;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  ok = true;
  return (int16_t)((hi << 8) | lo);
}

// Average gyro at rest; fails (keeps old bias) if car moved
bool calibrateGyro(int samples) {
  long sum = 0;
  float sumSq = 0;
  int good = 0;
  int16_t ref = 0;
  bool haveRef = false;
  for (int i = 0; i < samples; i++) {
    bool ok;
    int16_t z = readGyroZ(ok);
    if (ok) {
      if (!haveRef) { ref = z; haveRef = true; }
      long d = z - ref;
      sum += d;
      sumSq += (float)d * d;
      good++;
    }
    delay(2);
  }
  if (good < (samples * 4) / 5) return false;
  float mean = (float)sum / good;
  float var = sumSq / good - mean * mean;
  if (var > CAL_MAX_STD * CAL_MAX_STD) return false;
  gyroBias = ref + mean;
  return true;
}

void updateHeading() {
  unsigned long now = micros();
  lastDt = (now - lastMicros) / 1000000.0;
  lastMicros = now;
  bool ok;
  int16_t z = readGyroZ(ok);
  if (ok) {
    gyroRate = GYRO_SIGN * (z - gyroBias) / 131.0;
    i2cFails = 0;
  } else if (++i2cFails >= 20) {
    setupMPU();
    i2cFails = 0;
  }
  heading += gyroRate * lastDt;
}

float trueHeading() { return heading + AIM_TRIM_DEG; }


// Distance and speed
float traveledCm() {
  noInterrupts(); long l = leftCount, r = rightCount; interrupts();
  return ((labs(l) + labs(r)) / 2.0) / COUNTS_PER_CM;
}

void updateSpeed() {
  unsigned long now = millis();
  if (now - spdLast < 10) return;
  spdLast = now;
  float d = traveledCm();
  spdIdx = (spdIdx + 1) % SPD_N;
  spdD[spdIdx] = d;
  spdT[spdIdx] = now;
  int old = (spdIdx + 1) % SPD_N;
  unsigned long dt = now - spdT[old];
  if (dt > 0) speedCms = (d - spdD[old]) * 1000.0 / dt;
}

// Steady decel from vs (at zs) to ve (at ze)
float rampDown(float d, float zs, float ze, float vs, float ve) {
  if (d <= zs) return vs;
  if (d >= ze) return ve;
  float a = (vs * vs - ve * ve) / (2.0 * (ze - zs));
  return sqrt(ve * ve + 2.0 * a * (ze - d));
}

float brakeEarly(float earlyCm, float tunedCms, float v) {
  if (v < 0) v = 0;
  float r = v / tunedCms;
  return earlyCm * r * r;
}

// Fastest reverse speed that can still stop in time
float revTargetSpeed(float left) {
  if (left < 0) left = 0;
  float v = REV_BRAKE_TUNED_CMS * sqrt(REV_MARGIN * left / REV_BRAKE_EARLY_CM);
  v = min(REV_CMS, v);
  if (v < REV_MIN_CMS) v = REV_MIN_CMS;
  return v;
}

// Gentle slowdown into forward goal (keeps bottle on pusher)
float dropSpeed(float left) {
  if (left < 0) left = 0;
  return sqrt(DROP_END_CMS * DROP_END_CMS + 2.0 * DROP_DECEL_CMS2 * left);
}

void startLeg() {
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();
  unsigned long now = millis();
  for (int i = 0; i < SPD_N; i++) { spdD[i] = 0; spdT[i] = now; }
  spdIdx = 0; spdLast = now; speedCms = 0;
  lastDistCm = 0;
  headingInt = 0;
}

void updateSide(int dir) {
  float d = traveledCm();
  sideCm += dir * (d - lastDistCm) * sin(trueHeading() * DEG_TO_RAD);
  lastDistCm = d;
}


// Time estimate: follows the same speed plan as the car
float estimateDriveS() {
  float t = START_LOSS_S;

  // To bottle: cruise, slow, creep
  for (float x = 0.5; x < PUSH_AT_CM; x += 1.0) {
    float v = (x >= CRAWL_AT_CM) ? CONTACT_CMS
            : rampDown(x, SLOW_AT_CM, CRAWL_AT_CM, CRUISE_CMS, CONTACT_CMS);
    t += 1.0 / v;
  }

  // Push: ramp up, steady, slow with bottle
  float dropD  = (PUSH_CMS * PUSH_CMS - DROP_END_CMS * DROP_END_CMS) / (2.0 * DROP_DECEL_CMS2);
  float rampS  = PUSH_ACCEL_MS / 1000.0;
  float rampD  = (CONTACT_CMS + PUSH_CMS) / 2.0 * rampS;
  float steadyD = FWD_GOAL_CM - dropD - PUSH_AT_CM - rampD;
  t += rampS;
  if (steadyD > 0) t += steadyD / PUSH_CMS;
  t += (PUSH_CMS - DROP_END_CMS) / DROP_DECEL_CMS2 + STOP_LOSS_S;

  // Pause
  t += LEG_PAUSE_MS / 1000.0;

  // Reverse
  float revD = FWD_GOAL_CM - TARGET_CM + STOP_TRIM_CM;
  for (float x = 0.5; x < revD; x += 1.0) t += 1.0 / revTargetSpeed(revD - x);
  t += START_LOSS_S + STOP_LOSS_S;

  return t;
}


// Brake: ramp reverse power to brakePwm, then hold until stopped
void brakeUntilStopped(int dir, int brakePwm) {
  unsigned long t = millis(), still = 0;
  bool active = true;
  while (millis() - t < STOP_MAX_MS) {
    updateHeading();
    updateSide(dir);
    updateSpeed();
    unsigned long el = millis() - t;
    if (active && speedCms > ACTIVE_BRAKE_TO_CMS && el < ACTIVE_BRAKE_MAX_MS) {
      int pwm = brakePwm;
      if (el < BRAKE_RAMP_MS) pwm = (int)((long)brakePwm * el / BRAKE_RAMP_MS);
      reverseBrake(pwm, dir);
    } else {
      active = false;
      holdBrake();
      if (el > 60 && speedCms < STOPPED_CMS) {
        if (!still) still = millis();
        if (millis() - still >= STOP_SETTLE_MS) break;
      } else still = 0;
    }
  }
  holdBrake();
}


// Steering + motors
void applyMotors(int base, int dir) {
  if (base <= 0) { stopBoth(); return; }

  float target = constrain(-dir * KY * sideCm, -MAX_TARGET_DEG, MAX_TARGET_DEG);
  float err = target - trueHeading();
  headingInt = constrain(headingInt + err * lastDt, -MAX_CORR / KI, MAX_CORR / KI);
  float corr = constrain(STEER_SIGN * (KP * err + KI * headingInt - KD * gyroRate), -MAX_CORR, MAX_CORR);

  float s = (dir > 0) ? corr : -corr;
  float left = base - s / 2.0, right = base + s / 2.0;
  if (right > 255) { left -= right - 255; right = 255; }
  if (left > 255)  { right -= left - 255; left = 255; }
  int minSide = min(MIN_SIDE_SPEED, base);
  if (left < minSide) left = minSide;
  if (right < minSide) right = minSide;

  setLeft(dir * (int)left);
  setRight(dir * (int)right);
}

// Hold target speed: drive if slow, brake (up to brakeCap) if fast
// pwmMin = lowest drive power (car won't move below ~200)
void trackSpeed(float target, float v, int dir, int brakeCap, int pwmMin) {
  float err = target - v;
  if (err > 0) {
    int pwm = (v < STALL_CMS) ? STALL_PWM
            : (int)constrain(pwmMin + TRACK_KP * err, (float)pwmMin, 255.0);
    applyMotors(pwm, dir);
  } else if (-err > BRAKE_DEADBAND_CMS) {
    int p = (-err >= FULL_BRAKE_CMS) ? brakeCap
          : (int)constrain(BRAKE_KP * (-err), 0.0, (float)brakeCap);
    reverseBrake(p, dir);
  } else {
    stopBoth();
  }
}


// Legs
void driveForward(float goal) {
  unsigned long start = millis(), crawlStart = 0, rampStart = 0;
  bool crawling = false, pushing = false, touched = false;

  while (true) {
    updateHeading();
    updateSide(1);
    updateSpeed();
    unsigned long now = millis();
    if (now - start > MAX_LEG_MS) break;

    float d = traveledCm();
    float v = speedCms;
    if (d >= goal - brakeEarly(FWD_BRAKE_EARLY_CM, FWD_BRAKE_TUNED_CMS, v)) break;
    float dA = d + v * LOOKAHEAD_S;

    if (!crawling && d >= CRAWL_AT_CM) {
      crawling = true; crawlStart = now;
      runLog.crawlV = v;
    }
    if (!touched && d >= CONTACT_MP_CM) {
      touched = true;
      runLog.contactV = v;
    }
    if (!pushing && (d >= PUSH_AT_CM || (crawling && now - crawlStart > APPROACH_MAX_MS))) {
      pushing = true;
      rampStart = now;
    }

    float target;
    int brakeCap = BRAKE_PWM;
    if (pushing) {
      unsigned long t = now - rampStart;
      target = (t >= PUSH_ACCEL_MS) ? PUSH_CMS
             : CONTACT_CMS + (PUSH_CMS - CONTACT_CMS) * (float)t / PUSH_ACCEL_MS;
      // Drop-off: slow gently so bottle stays on pusher
      float drop = dropSpeed(goal - dA);
      if (drop < target) { target = drop; brakeCap = DROP_BRAKE_PWM; }
    } else {
      // Approach: plan ahead for lag, brake softly to avoid skids
      float dL = d + v * APPROACH_LAG_S;
      target = (dL >= CRAWL_AT_CM) ? CONTACT_CMS
             : rampDown(dL, SLOW_AT_CM, CRAWL_AT_CM, CRUISE_CMS, CONTACT_CMS);
      // Near creep speed: brake softly to avoid stalling (unless way too fast)
      brakeCap = (target < CONTACT_CMS + 15.0 && v < target + 25.0)
               ? CREEP_BRAKE_PWM : APPROACH_BRAKE_PWM;
    }

    // Creep + start of push: enough power to keep rolling with the bottle
    bool pickup = !pushing || (now - rampStart < PUSH_ACCEL_MS);
    int pwmMin = (pickup && target <= CONTACT_CMS + 20.0) ? CREEP_PWM_MIN : TRACK_PWM_MIN;

    if (now - start < KICK_MS) applyMotors(KICK_SPEED, 1);
    else trackSpeed(target, v, 1, brakeCap, pwmMin);
  }
  brakeUntilStopped(1, DROP_BRAKE_PWM);
}

void driveReverse(float goal) {
  unsigned long start = millis();
  bool kicking = true;
  while (true) {
    updateHeading();
    updateSide(-1);
    updateSpeed();
    unsigned long now = millis();
    if (now - start > MAX_LEG_MS) break;

    float d = traveledCm();
    float v = speedCms;
    float left = goal - d;
    if (left <= brakeEarly(REV_BRAKE_EARLY_CM, REV_BRAKE_TUNED_CMS, v)) break;

    float target = revTargetSpeed(left);
    if (kicking && (now - start >= KICK_MS || v >= target)) kicking = false;
    if (kicking) applyMotors(REV_KICK_SPEED, -1);
    else trackSpeed(target, v, -1, BRAKE_PWM, TRACK_PWM_MIN);
  }
  brakeUntilStopped(-1, BRAKE_PWM);
}


// Serial report
void printPlan(float driveS) {
  Serial.println(F("\n===== PLAN ====="));
  Serial.print(F("Start slowing at   ")); Serial.print(SLOW_AT_CM, 1);    Serial.println(F(" cm from Start"));
  Serial.print(F("Creep speed by     ")); Serial.print(CRAWL_AT_CM, 1);   Serial.println(F(" cm"));
  Serial.print(F("Touch bottle at    ")); Serial.print(CONTACT_MP_CM, 1); Serial.println(F(" cm"));
  Serial.print(F("Forward goal       ")); Serial.print(FWD_GOAL_CM, 1);   Serial.println(F(" cm"));
  Serial.print(F("Estimated drive    ")); Serial.print(driveS, 2);        Serial.println(F(" s"));
  Serial.print(F("Start delay        ")); Serial.print(startDelayMs / 1000.0, 2); Serial.println(F(" s"));
  if (SLOW_AT_CM < 0) Serial.println(F("NOTE: bottle is close - car never reaches full cruise speed"));
  if (tooSlow) Serial.println(F("WARNING: can't finish within the Target Time - raise speeds"));
}

void printLastRun() {
  RunLog r;
  EEPROM.get(0, r);
  Serial.println(F("\n===== LAST RUN ====="));
  if (r.magic != LOG_MAGIC) { Serial.println(F("(none saved yet)")); return; }
  Serial.print(F("Speed at creep point   ")); Serial.print(r.crawlV, 1);
  Serial.print(F(" cm/s  (want about ")); Serial.print(CONTACT_CMS, 0); Serial.println(F(")"));
  Serial.print(F("Speed touching bottle  ")); Serial.print(r.contactV, 1); Serial.println(F(" cm/s"));
  Serial.print(F("Forward goal/counted   ")); Serial.print(r.fwdGoal, 1);
  Serial.print(F(" / ")); Serial.print(r.fwdActual, 1); Serial.println(F(" cm"));
  Serial.print(F("Reverse goal/counted   ")); Serial.print(r.revGoal, 1);
  Serial.print(F(" / ")); Serial.print(r.revActual, 1); Serial.println(F(" cm"));
  Serial.print(F("Run time               ")); Serial.print(r.runS, 2); Serial.println(F(" s"));
  Serial.println(F("-- Where the car THINKS things ended (compare with your tape) --"));
  Serial.print(F("Bottle near side       ")); Serial.print(r.bottlePast, 1);
  Serial.println(F(" cm past the Bottle Line"));
  Serial.print(F("Rear MP                ")); Serial.print(fabs(r.targetMiss), 1);
  Serial.println(r.targetMiss >= 0 ? F(" cm PAST the Target (bottle side)")
                                   : F(" cm SHORT of the Target (start side)"));
  Serial.println(F("If the tape says the car/bottle went FARTHER than this, the wheels"));
  Serial.println(F("skidded while braking -> lower APPROACH_DECEL_CMS2 / APPROACH_BRAKE_PWM."));
  Serial.println(F("If the tape AGREES with this, fix the leftover with the trims."));
}


// Main
void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(ENC_LA, INPUT_PULLUP); pinMode(ENC_RA, INPUT_PULLUP);
  pinMode(ENC_LB, INPUT_PULLUP); pinMode(ENC_RB, INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  stopBoth();

  Serial.begin(115200);
  printLastRun();

  attachInterrupt(digitalPinToInterrupt(ENC_LA), leftA_ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), rightA_ISR, CHANGE);
  lastPortD = PIND;
  PCMSK2 |= (1 << PCINT20) | (1 << PCINT21);
  PCICR  |= (1 << PCIE2);

  startI2C();
  findMPU();
  setupMPU();
  while (!calibrateGyro(500)) {
    blinkFast(5);
    Wire.end();
    startI2C();
    findMPU();
    setupMPU();
  }

  // Start delay = Target Time - estimated drive + trim
  float driveS = estimateDriveS();
  float delayS = TARGET_TIME_S - driveS + TIME_TRIM_S;
  if (delayS < 0) { delayS = 0; tooSlow = true; }
  startDelayMs = (unsigned long)(delayS * 1000.0);

  printPlan(driveS);

  if (tooSlow) blinkSlow(3);
  digitalWrite(LED, HIGH);   // ready
}


void loop() {
  if (digitalRead(BUTTON) != LOW) return;
  unsigned long runStart = millis();   // Run Time starts at button press
  digitalWrite(LED, LOW);

  runLog.crawlV = -1;
  runLog.contactV = -1;

  // 1. Start delay (recalibrate gyro if time allows)
  if (startDelayMs >= RECAL_MIN_MS) {
    delay(RECAL_SETTLE_MS);
    calibrateGyro(RECAL_SAMPLES);
  }
  while (millis() - runStart < startDelayMs) {}

  // 2. Forward: approach, creep, push past line, slow, stop
  heading = 0;
  sideCm = 0;
  lastMicros = micros();
  startLeg();
  driveForward(FWD_GOAL_CM);

  // 3. Short pause, brake held
  unsigned long p = millis();
  while (millis() - p < LEG_PAUSE_MS) {
    holdBrake();
    updateHeading();
  }
  float fwdActual = traveledCm();

  // 4. Reverse rear MP onto Target
  float revGoal = fwdActual - TARGET_CM + STOP_TRIM_CM;
  float revActual = 0;
  if (revGoal > 3.0) {
    startLeg();
    driveReverse(revGoal);
    revActual = traveledCm();
  }
  float runS = (millis() - runStart) / 1000.0;

  // 5. Save run report
  holdBrake();
  runLog.magic      = LOG_MAGIC;
  runLog.fwdGoal    = FWD_GOAL_CM;
  runLog.fwdActual  = fwdActual;
  runLog.revGoal    = revGoal;
  runLog.revActual  = revActual;
  runLog.bottlePast = fwdActual + CONTACT_CM - TARGET_CM - BOTTLE_LINE_CM;
  runLog.targetMiss = (fwdActual - revActual) - TARGET_CM;
  runLog.runS       = runS;
  EEPROM.put(0, runLog);

  // 6. Done: hold brake, slow blink
  while (true) {
    holdBrake();
    digitalWrite(LED, (millis() / 500) % 2);
  }
}
