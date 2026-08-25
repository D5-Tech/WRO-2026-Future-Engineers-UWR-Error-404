/*
======================================================================
 WRO 2026 FUTURE ENGINEERS - OPEN CHALLENGE
 Board : Teensy 4.1  (NXP i.MX RT1062, 600 MHz)
 Features: 
 1. Encoder + IMU Odometry for Exact Final Stop (Smooth Coast Stop)
 2. Track-Width Sanity Check to handle inner square/obstacle shifts
 3. RPi5 serial START/STOP control (no board reboot, soft state reset)
======================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Encoder.h>
#include <Servo.h>
#include <math.h>

// ====================================================================
// 1. PIN MAP
// ====================================================================
#define LEFT_TRIG    4
#define LEFT_ECHO    5
#define RIGHT_TRIG   16
#define RIGHT_ECHO   17
#define FRONT_TRIG   20
#define FRONT_ECHO   21

#define MOTOR_PWM_A  8      // MDD3A PWM1A
#define MOTOR_PWM_B  9      // MDD3A PWM1B

#define ENCODER_A    10     // N25 encoder Blue
#define ENCODER_B    11     // N25 encoder Purple

#define SERVO_PIN    22     // MG90S signal
#define MPU_I2C_ADDR 0x68   // AD0 low = 0x68, AD0 high = 0x69

// ====================================================================
// 2. HARDWARE-DIRECTION FLIP SWITCHES
// ====================================================================
#define MOTOR_FWD_ON_B   1
#define ENCODER_SIGN     (+1)
#define STEER_SIGN       (+1)

// ====================================================================
// 3. MECHANICAL / STEERING CONSTANTS
// ====================================================================
const int   SERVO_CENTER      = 75;
const int   SERVO_LEFT_LIMIT  = 25;
const int   SERVO_RIGHT_LIMIT = 125;
const int   CORNER_STEER_LEFT  = 25;
const int   CORNER_STEER_RIGHT = 125;
const int   STEER_TRIM = 0;

// ====================================================================
// 4. ENCODER / WHEEL CALIBRATION
// ====================================================================
const float ENCODER_CPR    = 465.8f;
const float MM_PER_COUNT   = 0.3059f;
const float WHEEL_CIRC_MM  = 142.5f;

// ====================================================================
// 5. SPEED TARGETS
// ====================================================================
const float STRAIGHT_TARGET_RPM = 850.0f;
const float CORNER_TARGET_RPM   = 300.0f;
const float APPROACH_TARGET_RPM = 240.0f;
const float RETURN_RPM_FAST     = 260.0f;
const float RETURN_RPM_MED      = 150.0f;
const float RETURN_RPM_SLOW     = 85.0f; // അവസാന നിമിഷം പതുക്കെ നീങ്ങാനുള്ള സ്പീഡ്
const float MAX_TARGET_RPM      = 1200.0f;

// ====================================================================
// 6. RPM CONTROLLER
// ====================================================================
const float RPM_KP = 0.12f;
const float RPM_KI = 0.004f;
const float RPM_I_CLAMP = 120.0f;

const uint8_t FF_N = 8;
const float FF_PWM[FF_N] = { 50, 60, 70, 80, 90, 100, 110, 120 };
const float FF_RPM[FF_N] = { 104.51f, 129.50f, 154.32f, 179.05f,
                             204.55f, 228.60f, 255.05f, 280.64f };

// ====================================================================
// 7. STEERING CONTROLLERS & TRACK-WIDTH SANITY CHECK
// ====================================================================
const float KP_HEADING = 1.60f;
const float KD_HEADING = 0.30f;
const float KP_WALL = 0.75f;
const float KD_WALL = 0.15f;
const float SIDE_SAFE_CM = 12.0f;
const float KP_SIDE_AVOID = 1.20f;

const float HEADING_WEIGHT_CENTERED = 0.60f;  
const float HEADING_WEIGHT_OFFSET   = 0.15f;  
const float WALL_ERR_FADE_CM        = 15.0f;  

const float EXPECTED_TRACK_WIDTH_CM = 85.0f; 
const float TRACK_TOLERANCE_CM      = 18.0f; 

// ====================================================================
// 8. ULTRASONIC
// ====================================================================
const float ULTRA_MIN_CM = 2.0f;
const float ULTRA_MAX_CM = 250.0f;
const float OPEN_SIDE_CM = 105.0f;
const float SIDE_EMA_ALPHA = 0.55f;
const uint32_t ULTRA_ECHO_TIMEOUT_US = 15000;
const uint32_t ULTRA_GAP_US          = 12000;

// ====================================================================
// 9. CORNER DETECTION / TURNING
// ====================================================================
const float CORNER_FRONT_BASE_CM = 42.0f;
const uint8_t CORNER_CONFIRM_COUNT = 2;
const float MIN_SEGMENT_AFTER_CORNER_MM = 300.0f;
const float TURN_TARGET_DEG   = 90.0f;
const float TURN_EXIT_DEG     = 85.0f;
const float TURN_HARD_DEG     = 96.0f;
const uint32_t TURN_MIN_MS    = 120;
const uint32_t TURN_MAX_MS    = 1800;
const float TURN_FRONT_OPEN_CM = 55.0f;

// ====================================================================
// 10. EXACT FINAL RETURN (SMOOTH STOP)
// ====================================================================
// വണ്ടി കുറച്ചു കൂടി മുന്നോട്ട് പോകണമെങ്കിൽ വാല്യൂ കൂട്ടുക (ഉദാ: 100.0f)
// വണ്ടി നേരത്തെ നിൽക്കണമെങ്കിൽ നെഗറ്റീവ് വാല്യൂ നൽകുക (ഉദാ: -50.0f)
const float STOP_OFFSET_MM = 0.0f;  

// ====================================================================
// 11. TELEMETRY
// ====================================================================
#define TELEMETRY 1
const uint32_t TELEMETRY_MS = 120;

// ====================================================================
//  OBJECTS
// ====================================================================
Adafruit_MPU6050 mpu;
Encoder motorEncoder(ENCODER_A, ENCODER_B);
Servo   steering;

// ====================================================================
//  STATE MACHINE & FAILSAFE TIMERS
// ====================================================================
enum RobotState { WAIT_ARM, DRIVE_STRAIGHT, TURN_CORNER, FINAL_RETURN, FINISH, ERROR_STOP };
RobotState state = WAIT_ARM;

uint32_t lastValidImuMs = 0;
uint32_t lastValidUsMs[3] = {0, 0, 0};
const uint32_t SENSOR_TIMEOUT_MS = 500;

uint32_t stallStartMs = 0;
bool     isStalling = false;
uint32_t armWaitStartMs = 0;
uint32_t stallGraceUntil = 0;
const uint32_t STALL_GRACE_MS = 600;

// --- RPi5 serial run control ---------------------------------------
bool     armRequested      = false;  // set true when "START" received
bool     finishedAnnounced = false;  // guards one-shot FINISHED print
String   serialCmdBuf      = "";     // line buffer for incoming commands
const uint32_t ARM_SETTLE_MS = 300;  // brief settle after START before moving

// ====================================================================
//  IMU STATE & FILTER
// ====================================================================
bool  imuReady   = false;
float currentYaw = 0.0f;
float startYaw   = 0.0f;
float targetHeading = 0.0f;
float gyroZdps   = 0.0f;
float gyroBiasDps = 0.0f;
uint32_t lastImuUpdateUs = 0;
const float GYRO_SPIKE_DPS = 720.0f;

// ====================================================================
//  ENCODER / SPEED STATE
// ====================================================================
long  encStart      = 0;
long  encLastCtrl   = 0;
float currentRPM    = 0.0f;
float desiredRPM    = 0.0f;
float motorPWM      = 0.0f;
float rpmIntegral   = 0.0f;
uint32_t lastCtrlUs = 0;

// ====================================================================
//  ULTRASONIC STATE
// ====================================================================
struct Ultra { uint8_t trig; uint8_t echo; float cm; bool valid; };
Ultra us[3] = {
  { LEFT_TRIG,  LEFT_ECHO,  ULTRA_MAX_CM, false },
  { RIGHT_TRIG, RIGHT_ECHO, ULTRA_MAX_CM, false },
  { FRONT_TRIG, FRONT_ECHO, ULTRA_MAX_CM, false }
};
float leftEMA = ULTRA_MAX_CM, rightEMA = ULTRA_MAX_CM, frontEMA = ULTRA_MAX_CM;
bool sensorsSwept = false;

enum UState { US_IDLE, US_WAIT };
volatile uint32_t echoRiseUs = 0, echoWidthUs = 0;
volatile bool echoGotRise = false, echoDone = false;
int   usActive = -1, usNext = 0;
UState usState = US_IDLE;
uint32_t usTrigUs = 0, usNextTrigUs = 0;

// ====================================================================
//  LAP / CORNER STATE
// ====================================================================
long  corners = 0;
long  laps    = 0;
int   lockedTurnDir = 0;
uint8_t cornerConfirm = 0;
long  encAtLastCorner = 0;

bool  startToCorner1Known = false;
long  startToCorner1Counts = 0;

long  encAtTurn4Exit = 0;
bool  startStraightLengthKnown = false;
long  startStraightLengthCounts = 0;

// ====================================================================
//  TURN STATE
// ====================================================================
int      turnDir = 0;
float    turnStartYaw = 0.0f;
uint32_t turnStartMs  = 0;

// ====================================================================
//  START GEOMETRY
// ====================================================================
bool  startCaptured = false;
long  returnStartEnc = 0;
uint32_t lastTeleMs = 0;

// ====================================================================
//  SMALL HELPERS
// ====================================================================
static inline bool timeReached(uint32_t now, uint32_t target) { return ((int32_t)(now - target) >= 0); }
float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }
float headingErr(float cur, float ref) { return wrap180(cur - ref); }
float lerp(float a, float b, float t) { if (t < 0) t = 0; if (t > 1) t = 1; return a + (b - a) * t; }

// ====================================================================
//  MOTOR OUTPUT
// ====================================================================
void motorForward(int pwm) {
  pwm = constrain(pwm, 0, 255);
#if MOTOR_FWD_ON_B
  analogWrite(MOTOR_PWM_A, 0);   analogWrite(MOTOR_PWM_B, pwm);
#else
  analogWrite(MOTOR_PWM_B, 0);   analogWrite(MOTOR_PWM_A, pwm);
#endif
}

void motorReverse(int pwm) {
  pwm = constrain(pwm, 0, 255);
#if MOTOR_FWD_ON_B
  analogWrite(MOTOR_PWM_B, 0);   analogWrite(MOTOR_PWM_A, pwm);
#else
  analogWrite(MOTOR_PWM_A, 0);   analogWrite(MOTOR_PWM_B, pwm);
#endif
}

void motorCoast() {
  analogWrite(MOTOR_PWM_A, 0);   analogWrite(MOTOR_PWM_B, 0);
}

// ====================================================================
//  ENCODER READ HELPERS
// ====================================================================
long relCounts() { return (motorEncoder.read() - encStart) * ENCODER_SIGN; }
float travelledMM() { return relCounts() * MM_PER_COUNT; }
float vehicleSpeedMMs() { return currentRPM * WHEEL_CIRC_MM / 60.0f; }

// ====================================================================
//  FEED-FORWARD & RPM SET
// ====================================================================
float ffPWM(float rpm) {
  if (rpm <= FF_RPM[0]) return FF_PWM[0];
  for (uint8_t i = 0; i < FF_N - 1; i++) {
    if (rpm <= FF_RPM[i + 1]) {
      float t = (rpm - FF_RPM[i]) / (FF_RPM[i + 1] - FF_RPM[i]);
      return lerp(FF_PWM[i], FF_PWM[i + 1], t);
    }
  }
  float slope = (FF_PWM[FF_N - 1] - FF_PWM[FF_N - 2]) / (FF_RPM[FF_N - 1] - FF_RPM[FF_N - 2]);
  return FF_PWM[FF_N - 1] + (rpm - FF_RPM[FF_N - 1]) * slope;
}

void setRPM(float rpm) {
  float clamped = constrain(rpm, 0.0f, MAX_TARGET_RPM);
  if (clamped < desiredRPM - 60.0f) rpmIntegral *= 0.3f;
  desiredRPM = clamped;
}

// ====================================================================
//  RPM CLOSED-LOOP
// ====================================================================
void updateMotor() {
  uint32_t now = micros();
  if ((uint32_t)(now - lastCtrlUs) < 10000) return;
  float dt = (now - lastCtrlUs) / 1000000.0f;
  lastCtrlUs = now;

  long encNow = motorEncoder.read() * ENCODER_SIGN;
  long d = encNow - encLastCtrl;
  encLastCtrl = encNow;

  float raw = (fabsf((float)d) / ENCODER_CPR) * (60.0f / dt);
  currentRPM = 0.7f * currentRPM + 0.3f * raw;

  if (desiredRPM <= 0.5f) {
    rpmIntegral = 0.0f; motorPWM = 0.0f; motorCoast(); return;
  }

  float ff = ffPWM(desiredRPM);
  float err = desiredRPM - currentRPM;
  rpmIntegral += err * dt;
  rpmIntegral = constrain(rpmIntegral, -RPM_I_CLAMP, RPM_I_CLAMP);

  motorPWM = ff + RPM_KP * err + RPM_KI * rpmIntegral;
  motorPWM = constrain(motorPWM, 0.0f, 255.0f);
  motorForward((int)motorPWM);
}

// ====================================================================
//  MPU6050 GYRO CALIBRATION & YAW INTEGRATION
// ====================================================================
void calibrateGyro() {
  Serial.println("Calibrating gyro bias...");
  const int N = 500;
  double sum = 0.0;
  int count = 0;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, temp;
    if (mpu.getEvent(&a, &g, &temp)) {
      sum += g.gyro.z * 180.0 / PI;
      count++;
    }
    delay(2);
  }
  gyroBiasDps = (count > 0) ? (float)(sum / count) : 0.0f;
  Serial.print("Gyro Z bias: "); Serial.println(gyroBiasDps, 4);
}

void updateIMU() {
  uint32_t now = micros();
  float dt = (lastImuUpdateUs == 0) ? 0.01f : (now - lastImuUpdateUs) / 1000000.0f;
  lastImuUpdateUs = now;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

  sensors_event_t a, g, temp;
  if (!mpu.getEvent(&a, &g, &temp)) return;
  lastValidImuMs = millis();

  float gz = (g.gyro.z * 180.0f / PI) - gyroBiasDps;
  if (fabsf(gz) > GYRO_SPIKE_DPS) return;

  gyroZdps = gz;
  currentYaw = wrap180(currentYaw + gz * dt);

  if (!imuReady) {
    startYaw = currentYaw;
    targetHeading = currentYaw;
    imuReady = true;
  }
}

// ====================================================================
//  ULTRASONIC
// ====================================================================
void echoISR() {
  if (usActive < 0) return;
  if (digitalRead(us[usActive].echo)) {
    if (!echoGotRise) { echoRiseUs = micros(); echoGotRise = true; }
  } else {
    if (echoGotRise && !echoDone) { echoWidthUs = micros() - echoRiseUs; echoDone = true; }
  }
}

void usStart(int idx) {
  usActive = idx;
  echoGotRise = false; echoDone = false; echoRiseUs = 0; echoWidthUs = 0;
  attachInterrupt(digitalPinToInterrupt(us[idx].echo), echoISR, CHANGE);
  digitalWrite(us[idx].trig, LOW);  delayMicroseconds(2);
  digitalWrite(us[idx].trig, HIGH); delayMicroseconds(10);
  digitalWrite(us[idx].trig, LOW);
  usTrigUs = micros();
  usState = US_WAIT;
}

void usFinish(float cm, bool valid) {
  if (usActive < 0) return;
  detachInterrupt(digitalPinToInterrupt(us[usActive].echo));
  if (cm < ULTRA_MIN_CM) cm = ULTRA_MIN_CM;
  if (cm > ULTRA_MAX_CM) cm = ULTRA_MAX_CM;
  us[usActive].cm = cm; us[usActive].valid = valid;

  if (echoGotRise || valid) { lastValidUsMs[usActive] = millis(); }

  if (usActive == 0) leftEMA  = SIDE_EMA_ALPHA * cm + (1 - SIDE_EMA_ALPHA) * leftEMA;
  if (usActive == 1) rightEMA = SIDE_EMA_ALPHA * cm + (1 - SIDE_EMA_ALPHA) * rightEMA;
  if (usActive == 2) {
     frontEMA = SIDE_EMA_ALPHA * cm + (1 - SIDE_EMA_ALPHA) * frontEMA;
     sensorsSwept = true;
  }

  usActive = -1; usState = US_IDLE; usNext = (usNext + 1) % 3;
  usNextTrigUs = micros() + ULTRA_GAP_US;
}

void serviceUltrasonic() {
  uint32_t now = micros();
  if (usState == US_WAIT) {
    if (echoDone) {
      noInterrupts(); uint32_t w = echoWidthUs; echoDone = false; interrupts();
      float cm = w / 58.0f; usFinish(cm, (cm >= ULTRA_MIN_CM && cm <= ULTRA_MAX_CM));
      return;
    }
    if ((uint32_t)(now - usTrigUs) >= ULTRA_ECHO_TIMEOUT_US) usFinish(ULTRA_MAX_CM, false);
  } else {
    if (timeReached(now, usNextTrigUs)) usStart(usNext);
  }
}

float LEFT()  { return leftEMA;  } float RIGHT() { return rightEMA; } float FRONT() { return frontEMA; }
bool  leftOpen()  { return LEFT()  >= OPEN_SIDE_CM; } bool  rightOpen() { return RIGHT() >= OPEN_SIDE_CM; }

// ====================================================================
//  START GEOMETRY CAPTURE
// ====================================================================
void captureStart() {
  if (startCaptured || !imuReady) return;
  startYaw      = currentYaw; 
  targetHeading = currentYaw; 
  startCaptured = true;
}

// ====================================================================
//  STRAIGHT STEERING (WITH TRACK-WIDTH SANITY CHECK)
// ====================================================================
static float prevWallErr = 0.0f; static bool wallErrInit = false;
static float prevHeadErr = 0.0f; static bool headErrInit = false;
static uint32_t lastSteerUs = 0;

int computeStraightServo() {
  uint32_t now = micros();
  float dt = (lastSteerUs == 0) ? 0.02f : (now - lastSteerUs) / 1000000.0f;
  if (dt < 0.001f) dt = 0.001f;
  lastSteerUs = now;

  float l = LEFT(), r = RIGHT();
  float trackWidth = l + r;

  bool isTrackWidthNormal = (trackWidth > 50.0f && trackWidth < 130.0f && 
                             fabsf(trackWidth - EXPECTED_TRACK_WIDTH_CM) < TRACK_TOLERANCE_CM);

  bool bothWalls = (corners > 0) && (l < OPEN_SIDE_CM) && (r < OPEN_SIDE_CM) && isTrackWidthNormal;

  float hErr = imuReady ? headingErr(currentYaw, targetHeading) : 0.0f;

  if (bothWalls && fabsf(r - l) < 30.0f && fabsf(hErr) > 20.0f) {
    targetHeading = currentYaw;
    hErr = 0.0f;
    Serial.println("⚠️ WALL OVERRIDE: Resynced to walls.");
  }

  hErr = constrain(hErr, -15.0f, 15.0f);

  if (!headErrInit) { prevHeadErr = hErr; headErrInit = true; }
  float hDer = (hErr - prevHeadErr) / dt; prevHeadErr = hErr;
  float headingCorr = KP_HEADING * hErr + KD_HEADING * hDer;

  float correction;
  if (bothWalls) {
    float wErr = r - l;
    if (!wallErrInit) { prevWallErr = wErr; wallErrInit = true; }
    float wDer = (wErr - prevWallErr) / dt; prevWallErr = wErr;
    
    float headingWeight = lerp(HEADING_WEIGHT_CENTERED, HEADING_WEIGHT_OFFSET, fabsf(wErr) / WALL_ERR_FADE_CM);
    correction = (KP_WALL * wErr + KD_WALL * wDer) + headingWeight * headingCorr;
  } else {
    wallErrInit = false; 
    correction = headingCorr * 1.3f;
    
    if (l < OPEN_SIDE_CM && l < SIDE_SAFE_CM) correction += KP_SIDE_AVOID * (SIDE_SAFE_CM - l);
    if (r < OPEN_SIDE_CM && r < SIDE_SAFE_CM) correction -= KP_SIDE_AVOID * (SIDE_SAFE_CM - r);
  }

  int servo = SERVO_CENTER + STEER_TRIM + (int)lroundf(STEER_SIGN * correction);
  return constrain(servo, SERVO_LEFT_LIMIT, SERVO_RIGHT_LIMIT);
}

void applyStraightSteering() { steering.write(computeStraightServo()); }

// ====================================================================
//  CORNER DETECTION & TURN LOGIC
// ====================================================================
float cornerFrontThresholdCm() {
  float s = vehicleSpeedMMs();
  float t = CORNER_FRONT_BASE_CM;
  if (s > 600.0f) t = 90.0f; else if (s > 450.0f) t = 78.0f;
  else if (s > 300.0f) t = 64.0f; else if (s > 180.0f) t = 52.0f;
  return t;
}

bool detectCorner(int &dir) {
  if ((relCounts() - encAtLastCorner) * MM_PER_COUNT < MIN_SEGMENT_AFTER_CORNER_MM) return false;
  if (FRONT() > cornerFrontThresholdCm()) { cornerConfirm = 0; return false; }

  int candidate = 0;
  if (lockedTurnDir != 0) {
    if (!((lockedTurnDir == 1) ? leftOpen() : rightOpen())) { cornerConfirm = 0; return false; }
    candidate = lockedTurnDir;
  } else {
    if (leftOpen() && rightOpen()) candidate = (LEFT() > RIGHT()) ? 1 : 2;
    else if (leftOpen()) candidate = 1; else if (rightOpen()) candidate = 2;
    else { cornerConfirm = 0; return false; }
  }

  if (++cornerConfirm < CORNER_CONFIRM_COUNT) return false;
  cornerConfirm = 0; dir = candidate; return true;
}

void beginTurn(int dir) {
  if (corners == 0 && !startToCorner1Known) {
    startToCorner1Counts = max(0L, relCounts());
    startToCorner1Known = true;
  }

  if (corners == 4 && !startStraightLengthKnown) {
    startStraightLengthCounts = max(0L, relCounts() - encAtTurn4Exit);
    startStraightLengthKnown = true;
  }

  turnDir = dir; turnStartYaw = currentYaw; turnStartMs = millis();
  steering.write(dir == 1 ? CORNER_STEER_LEFT : CORNER_STEER_RIGHT);
  setRPM(CORNER_TARGET_RPM); state = TURN_CORNER;
}

void finishCorner(bool timedOut) {
  corners++; encAtLastCorner = relCounts();
  
  if (corners == 4) encAtTurn4Exit = relCounts();

  if (lockedTurnDir == 0) lockedTurnDir = turnDir;
  if (corners % 4 == 0) laps++;

  if (timedOut) {
    targetHeading = currentYaw;
  } else {
    float delta = headingErr(currentYaw, turnStartYaw);
    targetHeading = wrap180(targetHeading + roundf(delta / 90.0f) * 90.0f);
  }

  if (corners >= 12) {
    returnStartEnc = relCounts(); 
    steering.write(SERVO_CENTER); setRPM(RETURN_RPM_FAST); state = FINAL_RETURN; return;
  }
  steering.write(SERVO_CENTER); headErrInit = false; wallErrInit = false;
  setRPM(STRAIGHT_TARGET_RPM); state = DRIVE_STRAIGHT;
}

void handleTurn() {
  uint32_t elapsed = millis() - turnStartMs;
  float turned = fabsf(headingErr(currentYaw, turnStartYaw));

  if (elapsed > TURN_MAX_MS) { finishCorner(true); return; }

  int maxServo = (turnDir == 1) ? CORNER_STEER_LEFT : CORNER_STEER_RIGHT;
  int cmd = (turned < 60.0f) ? maxServo : (turned < 80.0f)
            ? (int)lroundf(lerp(maxServo, SERVO_CENTER + (maxServo - SERVO_CENTER) * 0.5f, (turned - 60.0f) / 20.0f))
            : (int)lroundf(lerp(SERVO_CENTER + (maxServo - SERVO_CENTER) * 0.25f, SERVO_CENTER, (turned - 80.0f) / 12.0f));

  steering.write(constrain(cmd, SERVO_LEFT_LIMIT, SERVO_RIGHT_LIMIT));
  setRPM(CORNER_TARGET_RPM);

  if (elapsed >= TURN_MIN_MS && ((turned >= TURN_EXIT_DEG && FRONT() > TURN_FRONT_OPEN_CM) || turned >= TURN_HARD_DEG))
    finishCorner(false);
}

// ====================================================================
//  FINAL RETURN LOGIC (SMOOTH STOP - NO REVERSE)
// ====================================================================
void handleFinalReturn() {
  applyStraightSteering(); 
  float travelledMMv = (relCounts() - returnStartEnc) * MM_PER_COUNT;
  
  float targetReturnMM = 0.0f;
  
  if (startStraightLengthKnown && startToCorner1Known) {
    targetReturnMM = max(0.0f, (startStraightLengthCounts - startToCorner1Counts) * MM_PER_COUNT);
  } else if (startToCorner1Known) {
    targetReturnMM = startToCorner1Counts * MM_PER_COUNT; 
  }

  // സേഫ്റ്റി അഡ്ജസ്റ്റ്മെന്റ് (വളരെ നേരത്തെ നിൽക്കുന്നത് തടയാൻ)
  if (targetReturnMM < 700.0f) {
    targetReturnMM = 700.0f; 
  }

  targetReturnMM += STOP_OFFSET_MM;
  float remainingMM = targetReturnMM - travelledMMv;

  // സ്പീഡ് പടിപടിയായി കുറയ്ക്കുന്നു
  if (remainingMM > 400.0f) {
    setRPM(RETURN_RPM_FAST);
  } else if (remainingMM > 150.0f) {
    setRPM(RETURN_RPM_MED);
  } else if (remainingMM > 15.0f) {
    setRPM(RETURN_RPM_SLOW);   // ടാർഗെറ്റിന് തൊട്ടടുത്ത് എത്തുമ്പോൾ വളരെ പതുക്കെയാക്കുന്നു
  } else {
    // കൃത്യം ടാർഗെറ്റ് എത്തിയാൽ നേരെ FINISH സ്റ്റേറ്റിലേക്ക് പോകുന്നു (ബ്രേക്ക് ഇല്ല)
    steering.write(SERVO_CENTER); 
    state = FINISH;
  }
}

// ====================================================================
//  TELEMETRY & FAILSAFE
// ====================================================================
const char* stateName() {
  switch (state) {
    case WAIT_ARM: return "ARM"; case DRIVE_STRAIGHT: return "DRIVE"; case TURN_CORNER: return "TURN";
    case FINAL_RETURN: return "RETURN"; case FINISH: return "FINISH"; case ERROR_STOP: return "ERR_STOP";
  } return "?";
}

void telemetry() {
#if TELEMETRY
  uint32_t now = millis(); if ((uint32_t)(now - lastTeleMs) < TELEMETRY_MS) return;
  lastTeleMs = now; if (!Serial) return;
  Serial.print("S="); Serial.print(stateName()); Serial.print(" LAP="); Serial.print(laps);
  Serial.print(" C="); Serial.print(corners); Serial.print(" L="); Serial.print(LEFT(), 0);
  Serial.print(" F="); Serial.print(FRONT(), 0); Serial.print(" R="); Serial.print(RIGHT(), 0);
  Serial.print(" Yaw="); Serial.print(currentYaw, 1); Serial.print(" MM="); Serial.print(travelledMM(), 0);
  Serial.print(" RPM="); Serial.print(currentRPM, 0); Serial.print(" SRV="); Serial.println(steering.read());
#endif
}

void triggerFailsafe(const char* reason) {
  Serial.println("\n\xF0\x9F\x9A\xA8 FAILSAFE TRIGGERED! \xF0\x9F\x9A\xA8");
  Serial.println(reason);
  steering.write(SERVO_CENTER);
  state = ERROR_STOP;
}

// ====================================================================
//  RPi5 SERIAL RUN CONTROL (START / STOP)
// ====================================================================
// Fully re-zeroes every per-run latch so the state machine behaves as if
// it had just been freshly booted, WITHOUT touching gyro calibration or
// resetting the Teensy itself. Safe to call from any state.
void resetRunState() {
  motorCoast();
  steering.write(SERVO_CENTER);

  // Re-zero encoder / speed control
  encStart    = motorEncoder.read();
  encLastCtrl = motorEncoder.read() * ENCODER_SIGN;
  currentRPM = 0.0f; desiredRPM = 0.0f; motorPWM = 0.0f; rpmIntegral = 0.0f;

  // Re-zero lap/corner/turn latches
  corners = 0; laps = 0; lockedTurnDir = 0; cornerConfirm = 0; encAtLastCorner = 0;
  startToCorner1Known = false; startToCorner1Counts = 0;
  encAtTurn4Exit = 0; startStraightLengthKnown = false; startStraightLengthCounts = 0;
  turnDir = 0;

  // Re-centre heading reference on current orientation (no gyro recal needed)
  startYaw = currentYaw; targetHeading = currentYaw;

  // Re-zero start/return geometry
  startCaptured = false; returnStartEnc = 0;

  headErrInit = false; wallErrInit = false;
  armRequested = false;
  finishedAnnounced = false;

  state = WAIT_ARM;
  Serial.println("STOPPED");
}

void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd == "START") {
    if (state == WAIT_ARM) {
      armRequested   = true;
      armWaitStartMs = millis();
      Serial.println("ARMED");
    }
  } else if (cmd == "STOP") {
    resetRunState();
  }
}

void serviceSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdBuf.length() > 0) {
        handleSerialCommand(serialCmdBuf);
        serialCmdBuf = "";
      }
    } else {
      serialCmdBuf += c;
      if (serialCmdBuf.length() > 32) serialCmdBuf = ""; // guard against garbage
    }
  }
}

// ====================================================================
//  SETUP & MAIN LOOP
// ====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(LEFT_TRIG, OUTPUT); pinMode(LEFT_ECHO, INPUT); 
  pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
  pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
  digitalWrite(LEFT_TRIG, LOW); digitalWrite(RIGHT_TRIG, LOW); digitalWrite(FRONT_TRIG, LOW);

  pinMode(MOTOR_PWM_A, OUTPUT); pinMode(MOTOR_PWM_B, OUTPUT);
  analogWriteResolution(8); analogWriteFrequency(MOTOR_PWM_A, 18000); analogWriteFrequency(MOTOR_PWM_B, 18000);
  motorCoast(); steering.attach(SERVO_PIN); steering.write(SERVO_CENTER);
  motorEncoder.write(0); encStart = 0; encLastCtrl = 0;

  Wire2.begin(); Wire2.setClock(400000);
  if (!mpu.begin(MPU_I2C_ADDR, &Wire2)) {
    Serial.println("\xE2\x9D\x8C MPU6050 not found.");
    while (true) { motorCoast(); delay(20); }
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  calibrateGyro();

  uint32_t t0 = millis();
  while (!imuReady && (millis() - t0) < 3000) { updateIMU(); delay(2); }

  lastCtrlUs = micros(); usState = US_IDLE; usNext = 0; usNextTrigUs = micros();
  uint32_t initTime = millis();
  lastValidImuMs = initTime; lastValidUsMs[0] = initTime; lastValidUsMs[1] = initTime; lastValidUsMs[2] = initTime;

  // Sit idle in WAIT_ARM until the RPi5 sends "START" over serial.
  armRequested = false;
  state = WAIT_ARM;
  Serial.println("READY");
}

void loop() {
  serviceSerialCommands();   // handle START/STOP from RPi5 first, every loop
  updateIMU();
  serviceUltrasonic();

  if (state != WAIT_ARM && state != FINISH && state != ERROR_STOP) {
    uint32_t now = millis();
    if (now - lastValidImuMs > SENSOR_TIMEOUT_MS) triggerFailsafe("\xE2\x9D\x8C IMU timeout");
    else if (now - lastValidUsMs[0] > SENSOR_TIMEOUT_MS) triggerFailsafe("\xE2\x9D\x8C LEFT US timeout");
    else if (now - lastValidUsMs[1] > SENSOR_TIMEOUT_MS) triggerFailsafe("\xE2\x9D\x8C RIGHT US timeout");
    else if (now - lastValidUsMs[2] > SENSOR_TIMEOUT_MS) triggerFailsafe("\xE2\x9D\x8C FRONT US timeout");
  }

  switch (state) {
    case WAIT_ARM: {
      motorCoast(); steering.write(SERVO_CENTER);
      uint32_t now = millis();
      lastValidImuMs = now; lastValidUsMs[0] = now; lastValidUsMs[1] = now; lastValidUsMs[2] = now;

      if (!armRequested) return;                          // idle until RPi5 sends START
      if (now - armWaitStartMs < ARM_SETTLE_MS) return;    // brief settle after START

      captureStart();
      if (startCaptured && imuReady) {
        headErrInit = false; wallErrInit = false; cornerConfirm = 0; encAtLastCorner = relCounts();
        setRPM(STRAIGHT_TARGET_RPM); state = DRIVE_STRAIGHT; armRequested = false;
        Serial.println("RUNNING");
      }
    } break;

    case DRIVE_STRAIGHT: {
      setRPM(FRONT() < cornerFrontThresholdCm() + 25.0f ? APPROACH_TARGET_RPM : STRAIGHT_TARGET_RPM);
      applyStraightSteering();
      int dir = 0; if (detectCorner(dir)) beginTurn(dir);
    } break;

    case TURN_CORNER: handleTurn(); break;
    case FINAL_RETURN: handleFinalReturn(); break;
    
    // ഫിനിഷ് ചെയ്യുമ്പോൾ പൂർണ്ണമായും പവർ കട്ട് ചെയ്ത് വണ്ടി സ്മൂത്ത് ആയി നിർത്തുന്നു (ബ്രേക്ക് ഇല്ല)
    case FINISH:
      steering.write(SERVO_CENTER);
      motorCoast();      
      desiredRPM = 0;
      if (!finishedAnnounced) { Serial.println("FINISHED"); finishedAnnounced = true; }
      break;

    case ERROR_STOP:
      steering.write(SERVO_CENTER);
      motorCoast(); 
      desiredRPM = 0;
      break;
  }

  if (state != FINISH && state != ERROR_STOP) updateMotor();
  telemetry();
}