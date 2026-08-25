/*
=============================================================================
  D5 TECH  -  WRO 2026 FUTURE ENGINEERS  -  OBSTACLE CHALLENGE (ROUND 2)
  wro2026_obstacle_teensy.ino        TEENSY 4.1 (NXP i.MX RT1062, 600 MHz)
=============================================================================

  This is the SLAVE. The Raspberry Pi 5 is the brain.

  Teensy owns everything that must never be late:
      - 3x HC-SR04 ping scheduling (non blocking, interrupt echo timing)
      - MPU6050 yaw integration with bias calibration
      - N25 encoder odometry + RPM closed loop (feed-forward + PI)
      - MG90S steering servo
      - the fast wall-centring PD
      - the IMU 90 degree corner turn
      - odometry maneuvers for parallel parking
      - every failsafe

  Pi owns: vision, pillar obedience, lap strategy, when a corner is allowed,
  and where in the corridor the car should sit.

  LINK: native USB CDC (/dev/ttyACM0). Baud is ignored. NOT UART Rx/Tx.

-----------------------------------------------------------------------------
  PROTOCOL  (identical to the header of wro2026_obstacle_pi.py)
-----------------------------------------------------------------------------
  Every line: $payload*HH\n     HH = XOR of every char between $ and *

  PI -> TEENSY
    $R,1 / $R,0                       arm / stop
    $Z                                soft reset of run state
    $D,<mode>,<offset>,<steer>,<speed>,<flags>      main command, 40 Hz
        mode   0 IDLE 1 LANE 2 AVOID 3 PARK 4 FINISH
        offset target lateral position in the 1000 mm corridor, mm from the
               centreline, POSITIVE = RIGHT, range -400..+400
        steer  steering feed-forward -1000..+1000, POSITIVE = RIGHT
        speed  speed cap 0..100 percent of RUN_MAX_RPM
        flags  b0 ALLOW_CORNER  b1 SLOW  b2 PILLAR_LEFT  b3 PILLAR_RIGHT
               b4 LAST_LAP      b5 HOLD_HEADING
    $M,<id>,<dist_mm>,<steer>,<speed>   odometry move, dist<0 = reverse
    $A,<id>,<ddeg>,<steer>,<speed>      IMU turn by angle
    $X                                  abort maneuver
    $P                                  ping

  TEENSY -> PI
    $T,<st>,<corners>,<laps>,<yaw10>,<L>,<F>,<R>,<odo>,<rpm>,<srv>,<mid>,<mst>
        50 Hz. L/F/R and odo in mm. yaw10 in deci-degrees. 2500 = no echo.
        st 0 WAIT_ARM 1 LANE 2 TURN 3 MANEUVER 4 FINISH 5 ERROR
        mst 0 idle 1 running 2 done 3 aborted
    $E,READY / ARMED / STOPPED / TURN,<dir> / CORNER,<n> / MDONE,<id>
       / MFAIL,<id> / ESTOP,<why> / PONG
=============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Encoder.h>
#include <Servo.h>
#include <math.h>

// ===========================================================================
// 1. PIN MAP  (unchanged from the open challenge build)
// ===========================================================================
#define LEFT_TRIG    4
#define LEFT_ECHO    5
#define RIGHT_TRIG   16
#define RIGHT_ECHO   17
#define FRONT_TRIG   20
#define FRONT_ECHO   21

#define MOTOR_PWM_A  8      // MDD3A PWM1A
#define MOTOR_PWM_B  9      // MDD3A PWM1B

#define ENCODER_A    10
#define ENCODER_B    11

#define SERVO_PIN    22
#define MPU_I2C_ADDR 0x68

// ===========================================================================
// 2. DIRECTION FLIP SWITCHES
// ===========================================================================
#define MOTOR_FWD_ON_B   1
#define ENCODER_SIGN     (+1)
#define STEER_SIGN       (+1)

// ===========================================================================
// 3. MECHANICAL / STEERING
// ===========================================================================
const int SERVO_CENTER      = 75;
const int SERVO_LEFT_LIMIT  = 25;
const int SERVO_RIGHT_LIMIT = 125;
const int SERVO_HALF_RANGE  = 50;     // centre -> limit, in servo degrees
const int STEER_TRIM        = 0;
const int CORNER_STEER_LEFT  = 25;
const int CORNER_STEER_RIGHT = 125;

// steer command is normalised -1000..+1000, positive = RIGHT
static inline int steerToServo(float norm) {
  norm = constrain(norm, -1000.0f, 1000.0f);
  int s = SERVO_CENTER + STEER_TRIM +
          (int)lroundf(STEER_SIGN * norm * (float)SERVO_HALF_RANGE / 1000.0f);
  return constrain(s, SERVO_LEFT_LIMIT, SERVO_RIGHT_LIMIT);
}

// ===========================================================================
// 4. ENCODER / WHEEL CALIBRATION
// ===========================================================================
const float ENCODER_CPR   = 465.8f;
const float MM_PER_COUNT  = 0.3059f;
const float WHEEL_CIRC_MM = 142.5f;

// ===========================================================================
// 5. SPEED
//    speed_pct from the Pi is a percentage of RUN_MAX_RPM.
// ===========================================================================
const float RUN_MAX_RPM   = 850.0f;
const float MAX_TARGET_RPM = 1200.0f;
const float TURN_RPM       = 300.0f;
const float MANEUVER_RPM   = 150.0f;
const float CREEP_RPM      = 90.0f;

// ===========================================================================
// 6. RPM CONTROLLER  (feed-forward table + PI)
// ===========================================================================
const float RPM_KP = 0.12f;
const float RPM_KI = 0.004f;
const float RPM_I_CLAMP = 120.0f;

const uint8_t FF_N = 8;
const float FF_PWM[FF_N] = { 50, 60, 70, 80, 90, 100, 110, 120 };
const float FF_RPM[FF_N] = { 104.51f, 129.50f, 154.32f, 179.05f,
                             204.55f, 228.60f, 255.05f, 280.64f };

// ===========================================================================
// 7. STEERING GAINS  (normalised units per mm / per degree)
//    These are the open-challenge gains converted:
//      old 0.75 servo-deg per cm  ->  1.50 norm per mm
//      old 1.60 servo-deg per deg -> 32.0 norm per deg
// ===========================================================================
const float K_WALL_P = 3.00f;      // norm per mm of lateral error
const float K_WALL_D = 0.60f;      // norm per mm/s
const float K_HEAD_P = 32.0f;      // norm per degree
const float K_HEAD_D = 6.0f;       // norm per deg/s
const float WALL_CORR_LIMIT = 900.0f;
const float HEADING_BLEND_CENTERED = 0.60f;
const float HEADING_BLEND_OFFSET   = 0.15f;
const float WALL_ERR_FADE_MM       = 75.0f;

// corridor geometry, obstacle round is always 1000 mm
const float CORRIDOR_MM      = 1000.0f;
const float HALF_CORRIDOR_MM = 500.0f;
const float TRACK_TOL_MM     = 200.0f;   // sanity band on (L+R)
const float OPEN_SIDE_MM     = 1050.0f;  // beyond this the side is "open"
const float SIDE_PANIC_MM    = 120.0f;   // wall this close = push away hard
const float K_SIDE_PANIC     = 2.40f;    // norm per mm

// ===========================================================================
// 8. ULTRASONIC
// ===========================================================================
const float ULTRA_MIN_MM = 20.0f;
const float ULTRA_MAX_MM = 2500.0f;
const float SIDE_EMA_ALPHA = 0.55f;
const uint32_t ULTRA_ECHO_TIMEOUT_US = 15000;
const uint32_t ULTRA_GAP_US = 12000;

// ===========================================================================
// 9. CORNER DETECTION / TURNING
// ===========================================================================
const float CORNER_FRONT_BASE_MM = 420.0f;
const uint8_t CORNER_CONFIRM_COUNT = 2;
const float MIN_SEGMENT_AFTER_CORNER_MM = 450.0f;
const float TURN_EXIT_DEG = 85.0f;
const float TURN_HARD_DEG = 96.0f;
const uint32_t TURN_MIN_MS = 120;
const uint32_t TURN_MAX_MS = 1900;
const float TURN_FRONT_OPEN_MM = 550.0f;
const int TOTAL_CORNERS = 12;

// ===========================================================================
// 10. SAFETY
// ===========================================================================
const uint32_t SENSOR_TIMEOUT_MS = 500;
const uint32_t PI_TIMEOUT_MS     = 400;   // no $D -> blind straight crawl
const uint32_t PI_DEAD_MS        = 3000;  // still nothing -> real failsafe
const uint32_t ARM_SETTLE_MS     = 250;
const float    FRONT_PANIC_MM    = 140.0f;
const uint32_t STALL_GRACE_MS    = 700;

// ===========================================================================
// 11. TELEMETRY
// ===========================================================================
const uint32_t TELEMETRY_MS = 20;   // 50 Hz

// ===========================================================================
//  OBJECTS
// ===========================================================================
Adafruit_MPU6050 mpu;
Encoder motorEncoder(ENCODER_A, ENCODER_B);
Servo   steering;

// ===========================================================================
//  STATE
// ===========================================================================
enum RobotState { ST_WAIT_ARM = 0, ST_LANE = 1, ST_TURN = 2,
                  ST_MANEUVER = 3, ST_FINISH = 4, ST_ERROR = 5 };
RobotState state = ST_WAIT_ARM;

// ---- command from the Pi ----
volatile uint8_t  cmdMode   = 0;
volatile float    cmdOffset = 0.0f;    // mm from centreline, + = right
volatile float    cmdSteerFF = 0.0f;   // -1000..1000
volatile uint8_t  cmdSpeed  = 0;       // 0..100
volatile uint8_t  cmdFlags  = 0;
uint32_t lastCmdMs = 0;

#define FLAG_ALLOW_CORNER  0x01
#define FLAG_SLOW          0x02
#define FLAG_PILLAR_LEFT   0x04
#define FLAG_PILLAR_RIGHT  0x08
#define FLAG_LAST_LAP      0x10
#define FLAG_HOLD_HEADING  0x20

// ---- maneuver ----
uint8_t  manId = 0;
uint8_t  manStat = 0;          // 0 idle 1 running 2 done 3 aborted
bool     manIsTurn = false;
float    manTargetMM = 0.0f;   // signed
float    manStartMM = 0.0f;
float    manTargetDeg = 0.0f;
float    manStartYaw = 0.0f;
float    manSteer = 0.0f;
float    manRPM = 0.0f;
uint32_t manStartMs = 0;
const uint32_t MAN_TIMEOUT_MS = 6000;

// ---- IMU ----
bool  imuReady = false;
float currentYaw = 0.0f;
float targetHeading = 0.0f;
float gyroZdps = 0.0f;
float gyroBiasDps = 0.0f;
uint32_t lastImuUpdateUs = 0;
uint32_t lastValidImuMs = 0;
const float GYRO_SPIKE_DPS = 720.0f;

// ---- encoder / speed ----
long  encStart = 0;
long  encLastCtrl = 0;
float currentRPM = 0.0f;
float desiredRPM = 0.0f;
float motorPWM = 0.0f;
float rpmIntegral = 0.0f;
uint32_t lastCtrlUs = 0;
bool  motorReverseMode = false;

// ---- ultrasonic ----
struct Ultra { uint8_t trig; uint8_t echo; float mm; bool valid; };
Ultra us[3] = {
  { LEFT_TRIG,  LEFT_ECHO,  ULTRA_MAX_MM, false },
  { RIGHT_TRIG, RIGHT_ECHO, ULTRA_MAX_MM, false },
  { FRONT_TRIG, FRONT_ECHO, ULTRA_MAX_MM, false }
};
float leftEMA = ULTRA_MAX_MM, rightEMA = ULTRA_MAX_MM, frontEMA = ULTRA_MAX_MM;
uint32_t lastValidUsMs[3] = {0, 0, 0};

enum UState { US_IDLE, US_WAIT };
volatile uint32_t echoRiseUs = 0, echoWidthUs = 0;
volatile bool echoGotRise = false, echoDone = false;
int   usActive = -1, usNext = 0;
UState usState = US_IDLE;
uint32_t usTrigUs = 0, usNextTrigUs = 0;

// ---- lap / corner ----
long  corners = 0;
long  laps = 0;
int   lockedTurnDir = 0;      // -1 left, +1 right
uint8_t cornerConfirm = 0;
float encAtLastCornerMM = 0.0f;
int   turnDir = 0;
float turnStartYaw = 0.0f;
uint32_t turnStartMs = 0;

// ---- run control ----
bool armRequested = false;
uint32_t armWaitStartMs = 0;
uint32_t lastTeleMs = 0;
uint32_t stallStartMs = 0;
bool     isStalling = false;
uint32_t stallGraceUntil = 0;

// ---- serial rx ----
char rxBuf[96];
uint8_t rxLen = 0;

// ===========================================================================
//  SMALL HELPERS
// ===========================================================================
static inline bool timeReached(uint32_t now, uint32_t target) {
  return ((int32_t)(now - target) >= 0);
}
float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}
float headingErr(float cur, float ref) { return wrap180(cur - ref); }
float lerpf(float a, float b, float t) {
  if (t < 0) t = 0; if (t > 1) t = 1;
  return a + (b - a) * t;
}

// ===========================================================================
//  NMEA STYLE FRAMING
// ===========================================================================
void sendLine(const char* body) {
  uint8_t chk = 0;
  for (const char* p = body; *p; ++p) chk ^= (uint8_t)*p;
  Serial.print('$');
  Serial.print(body);
  Serial.print('*');
  if (chk < 16) Serial.print('0');
  Serial.println(chk, HEX);
}

void sendEvent(const char* what) {
  char b[64];
  snprintf(b, sizeof(b), "E,%s", what);
  sendLine(b);
}

void sendEventInt(const char* what, long v) {
  char b[64];
  snprintf(b, sizeof(b), "E,%s,%ld", what, v);
  sendLine(b);
}

// ===========================================================================
//  MOTOR OUTPUT
// ===========================================================================
void motorForward(int pwm) {
  pwm = constrain(pwm, 0, 255);
#if MOTOR_FWD_ON_B
  analogWrite(MOTOR_PWM_A, 0); analogWrite(MOTOR_PWM_B, pwm);
#else
  analogWrite(MOTOR_PWM_B, 0); analogWrite(MOTOR_PWM_A, pwm);
#endif
}

void motorBackward(int pwm) {
  pwm = constrain(pwm, 0, 255);
#if MOTOR_FWD_ON_B
  analogWrite(MOTOR_PWM_B, 0); analogWrite(MOTOR_PWM_A, pwm);
#else
  analogWrite(MOTOR_PWM_A, 0); analogWrite(MOTOR_PWM_B, pwm);
#endif
}

void motorCoast() {
  analogWrite(MOTOR_PWM_A, 0); analogWrite(MOTOR_PWM_B, 0);
}

// ===========================================================================
//  ODOMETRY
// ===========================================================================
long relCounts() { return (motorEncoder.read() - encStart) * ENCODER_SIGN; }
float odoMM() { return relCounts() * MM_PER_COUNT; }
float vehicleSpeedMMs() { return currentRPM * WHEEL_CIRC_MM / 60.0f; }

// ===========================================================================
//  RPM CONTROL
// ===========================================================================
float ffPWM(float rpm) {
  if (rpm <= FF_RPM[0]) return FF_PWM[0];
  for (uint8_t i = 0; i < FF_N - 1; i++) {
    if (rpm <= FF_RPM[i + 1]) {
      float t = (rpm - FF_RPM[i]) / (FF_RPM[i + 1] - FF_RPM[i]);
      return lerpf(FF_PWM[i], FF_PWM[i + 1], t);
    }
  }
  float slope = (FF_PWM[FF_N - 1] - FF_PWM[FF_N - 2]) /
                (FF_RPM[FF_N - 1] - FF_RPM[FF_N - 2]);
  return FF_PWM[FF_N - 1] + (rpm - FF_RPM[FF_N - 1]) * slope;
}

void setRPM(float rpm, bool reverse) {
  float clamped = constrain(rpm, 0.0f, MAX_TARGET_RPM);
  if (clamped < desiredRPM - 60.0f) rpmIntegral *= 0.3f;
  desiredRPM = clamped;
  motorReverseMode = reverse;
}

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
    rpmIntegral = 0.0f; motorPWM = 0.0f; motorCoast();
    isStalling = false;
    return;
  }

  float ff = ffPWM(desiredRPM);
  float err = desiredRPM - currentRPM;
  rpmIntegral += err * dt;
  rpmIntegral = constrain(rpmIntegral, -RPM_I_CLAMP, RPM_I_CLAMP);

  motorPWM = ff + RPM_KP * err + RPM_KI * rpmIntegral;
  motorPWM = constrain(motorPWM, 0.0f, 255.0f);

  if (motorReverseMode) motorBackward((int)motorPWM);
  else                  motorForward((int)motorPWM);

  // stall watchdog: commanding real power but the wheels are not moving
  uint32_t ms = millis();
  if (motorPWM > 90.0f && currentRPM < 25.0f && timeReached(ms, stallGraceUntil)) {
    if (!isStalling) { isStalling = true; stallStartMs = ms; }
  } else {
    isStalling = false;
  }
}

// ===========================================================================
//  IMU
// ===========================================================================
void calibrateGyro() {
  const int N = 500;
  double sum = 0.0;
  int count = 0;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, temp;
    if (mpu.getEvent(&a, &g, &temp)) { sum += g.gyro.z * 180.0 / PI; count++; }
    delay(2);
  }
  gyroBiasDps = (count > 0) ? (float)(sum / count) : 0.0f;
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

  if (!imuReady) { targetHeading = currentYaw; imuReady = true; }
}

// ===========================================================================
//  ULTRASONIC  (one sensor in flight at a time, echo timed by interrupt)
// ===========================================================================
void echoISR() {
  if (usActive < 0) return;
  if (digitalRead(us[usActive].echo)) {
    if (!echoGotRise) { echoRiseUs = micros(); echoGotRise = true; }
  } else {
    if (echoGotRise && !echoDone) {
      echoWidthUs = micros() - echoRiseUs; echoDone = true;
    }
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

void usFinish(float mm, bool valid) {
  if (usActive < 0) return;
  detachInterrupt(digitalPinToInterrupt(us[usActive].echo));
  if (mm < ULTRA_MIN_MM) mm = ULTRA_MIN_MM;
  if (mm > ULTRA_MAX_MM) mm = ULTRA_MAX_MM;
  us[usActive].mm = mm; us[usActive].valid = valid;
  if (echoGotRise || valid) lastValidUsMs[usActive] = millis();

  if (usActive == 0) leftEMA  = SIDE_EMA_ALPHA * mm + (1 - SIDE_EMA_ALPHA) * leftEMA;
  if (usActive == 1) rightEMA = SIDE_EMA_ALPHA * mm + (1 - SIDE_EMA_ALPHA) * rightEMA;
  if (usActive == 2) frontEMA = SIDE_EMA_ALPHA * mm + (1 - SIDE_EMA_ALPHA) * frontEMA;

  usActive = -1; usState = US_IDLE; usNext = (usNext + 1) % 3;
  usNextTrigUs = micros() + ULTRA_GAP_US;
}

void serviceUltrasonic() {
  uint32_t now = micros();
  if (usState == US_WAIT) {
    if (echoDone) {
      noInterrupts(); uint32_t w = echoWidthUs; echoDone = false; interrupts();
      float mm = w / 5.8f;                        // us -> mm
      usFinish(mm, (mm >= ULTRA_MIN_MM && mm <= ULTRA_MAX_MM));
      return;
    }
    if ((uint32_t)(now - usTrigUs) >= ULTRA_ECHO_TIMEOUT_US)
      usFinish(ULTRA_MAX_MM, false);
  } else {
    if (timeReached(now, usNextTrigUs)) usStart(usNext);
  }
}

float LEFT()  { return leftEMA;  }
float RIGHT() { return rightEMA; }
float FRONT() { return frontEMA; }
bool leftOpen()  { return LEFT()  >= OPEN_SIDE_MM; }
bool rightOpen() { return RIGHT() >= OPEN_SIDE_MM; }

// ===========================================================================
//  LANE STEERING
//  The Pi tells us WHERE to be. This turns that into a servo angle.
//
//  car_off = (LEFT - RIGHT) / 2      mm from the corridor centreline, + right
//  err     = cmdOffset - car_off     + means "move right"
// ===========================================================================
static float prevWallErr = 0.0f; static bool wallErrInit = false;
static float prevHeadErr = 0.0f; static bool headErrInit = false;
static uint32_t lastSteerUs = 0;

int computeLaneServo() {
  uint32_t now = micros();
  float dt = (lastSteerUs == 0) ? 0.02f : (now - lastSteerUs) / 1000000.0f;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.20f)  dt = 0.02f;
  lastSteerUs = now;

  float l = LEFT(), r = RIGHT();
  float sum = l + r;
  bool bothWalls = (corners > 0) && !leftOpen() && !rightOpen() &&
                   fabsf(sum - CORRIDOR_MM) < TRACK_TOL_MM;
  bool holdHeading = (cmdFlags & FLAG_HOLD_HEADING) != 0;

  // ---- heading term ----
  float hErr = imuReady ? headingErr(currentYaw, targetHeading) : 0.0f;

  // if the walls say we are square in the corridor but the gyro disagrees
  // badly, trust the walls and re-zero the heading reference (gyro drift)
  if (bothWalls && fabsf(r - l) < 300.0f && fabsf(hErr) > 20.0f) {
    targetHeading = currentYaw;
    hErr = 0.0f;
  }
  hErr = constrain(hErr, -15.0f, 15.0f);
  if (!headErrInit) { prevHeadErr = hErr; headErrInit = true; }
  float hDer = (hErr - prevHeadErr) / dt; prevHeadErr = hErr;
  // same sign as the open-challenge firmware: +yaw error -> steer right
  float headingCorr = K_HEAD_P * hErr + K_HEAD_D * hDer;

  float corr;

  if (holdHeading || (leftOpen() && rightOpen())) {
    // no usable walls -> hold the IMU heading only
    wallErrInit = false;
    corr = headingCorr;
  } else {
    float wErr;
    if (bothWalls) {
      float carOff = (l - r) * 0.5f;
      wErr = cmdOffset - carOff;
    } else if (!rightOpen()) {
      // only the right wall is usable
      float wantRight = HALF_CORRIDOR_MM - cmdOffset;
      wErr = r - wantRight;              // r too big -> we are left -> go right
    } else {
      // only the left wall is usable
      float wantLeft = HALF_CORRIDOR_MM + cmdOffset;
      wErr = wantLeft - l;
    }

    if (!wallErrInit) { prevWallErr = wErr; wallErrInit = true; }
    float wDer = (wErr - prevWallErr) / dt; prevWallErr = wErr;

    float wallCorr = K_WALL_P * wErr + K_WALL_D * wDer;
    float blend = lerpf(HEADING_BLEND_CENTERED, HEADING_BLEND_OFFSET,
                        fabsf(wErr) / WALL_ERR_FADE_MM);
    corr = wallCorr + blend * headingCorr;
  }

  // ---- hard wall panic, always on top ----
  if (!leftOpen()  && l < SIDE_PANIC_MM) corr += K_SIDE_PANIC * (SIDE_PANIC_MM - l);
  if (!rightOpen() && r < SIDE_PANIC_MM) corr -= K_SIDE_PANIC * (SIDE_PANIC_MM - r);

  // ---- the Pi's vision feed-forward ----
  corr += cmdSteerFF;

  // ---- never let the car drift toward a pillar the camera can see ----
  if ((cmdFlags & FLAG_PILLAR_LEFT)  && corr < 0) corr *= 0.35f;
  if ((cmdFlags & FLAG_PILLAR_RIGHT) && corr > 0) corr *= 0.35f;

  corr = constrain(corr, -WALL_CORR_LIMIT, WALL_CORR_LIMIT);
  return steerToServo(corr);
}

// ===========================================================================
//  CORNER DETECTION
// ===========================================================================
float cornerFrontThresholdMM() {
  float s = vehicleSpeedMMs();
  if (s > 600.0f) return 900.0f;
  if (s > 450.0f) return 780.0f;
  if (s > 300.0f) return 640.0f;
  if (s > 180.0f) return 520.0f;
  return CORNER_FRONT_BASE_MM;
}

bool detectCorner(int &dir) {
  if (!(cmdFlags & FLAG_ALLOW_CORNER)) { cornerConfirm = 0; return false; }
  if (odoMM() - encAtLastCornerMM < MIN_SEGMENT_AFTER_CORNER_MM) return false;
  if (FRONT() > cornerFrontThresholdMM()) { cornerConfirm = 0; return false; }

  int candidate = 0;
  if (lockedTurnDir != 0) {
    if (!((lockedTurnDir < 0) ? leftOpen() : rightOpen())) {
      cornerConfirm = 0; return false;
    }
    candidate = lockedTurnDir;
  } else {
    if (leftOpen() && rightOpen()) candidate = (LEFT() > RIGHT()) ? -1 : +1;
    else if (leftOpen())  candidate = -1;
    else if (rightOpen()) candidate = +1;
    else { cornerConfirm = 0; return false; }
  }

  if (++cornerConfirm < CORNER_CONFIRM_COUNT) return false;
  cornerConfirm = 0; dir = candidate; return true;
}

void beginTurn(int dir) {
  turnDir = dir;
  turnStartYaw = currentYaw;
  turnStartMs = millis();
  steering.write(dir < 0 ? CORNER_STEER_LEFT : CORNER_STEER_RIGHT);
  setRPM(TURN_RPM, false);
  state = ST_TURN;
  sendEventInt("TURN", dir);
}

void finishCorner(bool timedOut) {
  corners++;
  encAtLastCornerMM = odoMM();
  if (lockedTurnDir == 0) lockedTurnDir = turnDir;
  laps = corners / 4;

  if (timedOut) {
    targetHeading = currentYaw;
  } else {
    float delta = headingErr(currentYaw, turnStartYaw);
    targetHeading = wrap180(targetHeading + roundf(delta / 90.0f) * 90.0f);
  }

  steering.write(SERVO_CENTER);
  headErrInit = false; wallErrInit = false;
  sendEventInt("CORNER", corners);
  state = ST_LANE;
}

void handleTurn() {
  uint32_t elapsed = millis() - turnStartMs;
  float turned = fabsf(headingErr(currentYaw, turnStartYaw));

  if (elapsed > TURN_MAX_MS) { finishCorner(true); return; }

  int maxServo = (turnDir < 0) ? CORNER_STEER_LEFT : CORNER_STEER_RIGHT;
  int cmd;
  if (turned < 60.0f) {
    cmd = maxServo;
  } else if (turned < 80.0f) {
    cmd = (int)lroundf(lerpf(maxServo,
             SERVO_CENTER + (maxServo - SERVO_CENTER) * 0.5f,
             (turned - 60.0f) / 20.0f));
  } else {
    cmd = (int)lroundf(lerpf(SERVO_CENTER + (maxServo - SERVO_CENTER) * 0.25f,
             SERVO_CENTER, (turned - 80.0f) / 12.0f));
  }
  steering.write(constrain(cmd, SERVO_LEFT_LIMIT, SERVO_RIGHT_LIMIT));
  setRPM(TURN_RPM, false);

  if (elapsed >= TURN_MIN_MS &&
      ((turned >= TURN_EXIT_DEG && FRONT() > TURN_FRONT_OPEN_MM) ||
        turned >= TURN_HARD_DEG))
    finishCorner(false);
}

// ===========================================================================
//  MANEUVERS  (parking, recovery)
// ===========================================================================
void startMove(uint8_t id, float distMM, float steerNorm, uint8_t speedPct) {
  manId = id; manIsTurn = false; manStat = 1;
  manTargetMM = distMM;
  manStartMM = odoMM();
  manSteer = steerNorm;
  manRPM = (speedPct > 0) ? (RUN_MAX_RPM * speedPct / 100.0f) : MANEUVER_RPM;
  if (manRPM > 320.0f) manRPM = 320.0f;      // maneuvers stay slow, always
  manStartMs = millis();
  stallGraceUntil = manStartMs + STALL_GRACE_MS;
  steering.write(steerToServo(manSteer));
  state = ST_MANEUVER;
}

void startTurnTo(uint8_t id, float ddeg, float steerNorm, uint8_t speedPct) {
  manId = id; manIsTurn = true; manStat = 1;
  manTargetDeg = ddeg;
  manStartYaw = currentYaw;
  manSteer = (steerNorm != 0.0f) ? steerNorm : (ddeg > 0 ? 1000.0f : -1000.0f);
  manRPM = (speedPct > 0) ? (RUN_MAX_RPM * speedPct / 100.0f) : TURN_RPM;
  if (manRPM > 360.0f) manRPM = 360.0f;
  manStartMs = millis();
  stallGraceUntil = manStartMs + STALL_GRACE_MS;
  steering.write(steerToServo(manSteer));
  state = ST_MANEUVER;
}

void endManeuver(bool ok) {
  motorCoast();
  desiredRPM = 0.0f;
  steering.write(SERVO_CENTER);
  manStat = ok ? 2 : 3;
  headErrInit = false; wallErrInit = false;
  if (ok) sendEventInt("MDONE", manId);
  else    sendEventInt("MFAIL", manId);
  state = ST_LANE;
}

void handleManeuver() {
  if (millis() - manStartMs > MAN_TIMEOUT_MS) { endManeuver(false); return; }
  if (isStalling && millis() - stallStartMs > 400) { endManeuver(false); return; }

  steering.write(steerToServo(manSteer));

  if (manIsTurn) {
    float turned = headingErr(currentYaw, manStartYaw);
    bool done = (manTargetDeg >= 0) ? (turned >= manTargetDeg - 2.0f)
                                    : (turned <= manTargetDeg + 2.0f);
    setRPM(manRPM, false);
    if (done) { targetHeading = currentYaw; endManeuver(true); }
    return;
  }

  float travelled = odoMM() - manStartMM;
  bool reverse = (manTargetMM < 0.0f);
  float remaining = reverse ? (travelled - manTargetMM)   // both negative
                            : (manTargetMM - travelled);

  // reversing blind is dangerous: bail out if the rear is about to hit
  // something we can still see with the side sensors going hard tight
  if (remaining <= 3.0f) { endManeuver(true); return; }

  float rpm = manRPM;
  if (remaining < 60.0f) rpm = CREEP_RPM;
  else if (remaining < 140.0f) rpm = fminf(rpm, MANEUVER_RPM);
  setRPM(rpm, reverse);
}

// ===========================================================================
//  RUN CONTROL
// ===========================================================================
void resetRunState() {
  motorCoast();
  steering.write(SERVO_CENTER);

  encStart = motorEncoder.read();
  encLastCtrl = motorEncoder.read() * ENCODER_SIGN;
  currentRPM = 0.0f; desiredRPM = 0.0f; motorPWM = 0.0f; rpmIntegral = 0.0f;
  motorReverseMode = false;

  corners = 0; laps = 0; lockedTurnDir = 0; cornerConfirm = 0;
  encAtLastCornerMM = 0.0f; turnDir = 0;

  targetHeading = currentYaw;
  headErrInit = false; wallErrInit = false;

  manId = 0; manStat = 0; manIsTurn = false;

  cmdMode = 0; cmdOffset = 0.0f; cmdSteerFF = 0.0f; cmdSpeed = 0; cmdFlags = 0;

  armRequested = false;
  isStalling = false;
  state = ST_WAIT_ARM;
}

void triggerFailsafe(const char* why) {
  motorCoast();
  desiredRPM = 0.0f;
  steering.write(SERVO_CENTER);
  state = ST_ERROR;
  char b[48];
  snprintf(b, sizeof(b), "ESTOP,%s", why);
  sendEvent(b);
}

// ===========================================================================
//  COMMAND PARSING
// ===========================================================================
void handleCommand(char* body) {
  // body is the payload between $ and *, already checksum verified
  char* save = NULL;
  char* tok = strtok_r(body, ",", &save);
  if (!tok) return;

  if (tok[0] == 'D') {
    int f[5] = {0, 0, 0, 0, 0};
    for (int i = 0; i < 5; i++) {
      tok = strtok_r(NULL, ",", &save);
      if (!tok) return;
      f[i] = atoi(tok);
    }
    cmdMode    = (uint8_t)constrain(f[0], 0, 4);
    cmdOffset  = (float)constrain(f[1], -400, 400);
    cmdSteerFF = (float)constrain(f[2], -1000, 1000);
    cmdSpeed   = (uint8_t)constrain(f[3], 0, 100);
    cmdFlags   = (uint8_t)f[4];
    lastCmdMs  = millis();

  } else if (tok[0] == 'R') {
    tok = strtok_r(NULL, ",", &save);
    if (!tok) return;
    if (atoi(tok) == 1) {
      if (state == ST_WAIT_ARM) {
        armRequested = true;
        armWaitStartMs = millis();
        lastCmdMs = millis();
        sendEvent("ARMED");
      }
    } else {
      resetRunState();
      sendEvent("STOPPED");
    }

  } else if (tok[0] == 'Z') {
    resetRunState();
    sendEvent("STOPPED");

  } else if (tok[0] == 'M') {
    int id = 0, dist = 0, st = 0, sp = 0;
    tok = strtok_r(NULL, ",", &save); if (!tok) return; id   = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; dist = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; st   = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; sp   = atoi(tok);
    if (state == ST_LANE || state == ST_MANEUVER)
      startMove((uint8_t)id, (float)dist, (float)st, (uint8_t)sp);

  } else if (tok[0] == 'A') {
    int id = 0, dd = 0, st = 0, sp = 0;
    tok = strtok_r(NULL, ",", &save); if (!tok) return; id = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; dd = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; st = atoi(tok);
    tok = strtok_r(NULL, ",", &save); if (!tok) return; sp = atoi(tok);
    if (state == ST_LANE || state == ST_MANEUVER)
      startTurnTo((uint8_t)id, (float)dd, (float)st, (uint8_t)sp);

  } else if (tok[0] == 'X') {
    if (state == ST_MANEUVER) endManeuver(false);

  } else if (tok[0] == 'P') {
    sendEvent("PONG");
  }
}

void serviceSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        // expect  $payload*HH
        if (rxBuf[0] == '$' && rxLen >= 4 && rxBuf[rxLen - 3] == '*') {
          rxBuf[rxLen - 3] = '\0';
          uint8_t chk = 0;
          for (uint8_t i = 1; rxBuf[i]; i++) chk ^= (uint8_t)rxBuf[i];
          uint8_t got = (uint8_t)strtol(&rxBuf[rxLen - 2], NULL, 16);
          if (chk == got) handleCommand(&rxBuf[1]);
        }
        rxLen = 0;
      }
    } else {
      if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
      else rxLen = 0;                       // garbage guard
    }
  }
}

// ===========================================================================
//  TELEMETRY
// ===========================================================================
void telemetry() {
  uint32_t now = millis();
  if ((uint32_t)(now - lastTeleMs) < TELEMETRY_MS) return;
  lastTeleMs = now;

  char b[110];
  snprintf(b, sizeof(b),
           "T,%d,%ld,%ld,%d,%d,%d,%d,%ld,%d,%d,%d,%d",
           (int)state, corners, laps,
           (int)lroundf(currentYaw * 10.0f),
           (int)lroundf(LEFT()), (int)lroundf(FRONT()), (int)lroundf(RIGHT()),
           (long)lroundf(odoMM()),
           (int)lroundf(currentRPM),
           (int)steering.read(),
           (int)manId, (int)manStat);
  sendLine(b);
}

// ===========================================================================
//  SETUP
// ===========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(LEFT_TRIG, OUTPUT);  pinMode(LEFT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
  pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
  digitalWrite(LEFT_TRIG, LOW);
  digitalWrite(RIGHT_TRIG, LOW);
  digitalWrite(FRONT_TRIG, LOW);

  pinMode(MOTOR_PWM_A, OUTPUT); pinMode(MOTOR_PWM_B, OUTPUT);
  analogWriteResolution(8);
  analogWriteFrequency(MOTOR_PWM_A, 18000);
  analogWriteFrequency(MOTOR_PWM_B, 18000);
  motorCoast();

  steering.attach(SERVO_PIN);
  steering.write(SERVO_CENTER);

  motorEncoder.write(0); encStart = 0; encLastCtrl = 0;

  Wire2.begin(); Wire2.setClock(400000);
  if (!mpu.begin(MPU_I2C_ADDR, &Wire2)) {
    while (true) { motorCoast(); sendEvent("ESTOP,MPU_NOT_FOUND"); delay(500); }
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  calibrateGyro();

  uint32_t t0 = millis();
  while (!imuReady && (millis() - t0) < 3000) { updateIMU(); delay(2); }

  lastCtrlUs = micros();
  usState = US_IDLE; usNext = 0; usNextTrigUs = micros();
  uint32_t t = millis();
  lastValidImuMs = t;
  lastValidUsMs[0] = t; lastValidUsMs[1] = t; lastValidUsMs[2] = t;

  state = ST_WAIT_ARM;
  sendEvent("READY");
}

// ===========================================================================
//  MAIN LOOP
// ===========================================================================
void loop() {
  serviceSerial();
  updateIMU();
  serviceUltrasonic();

  uint32_t now = millis();

  // ---- sensor failsafes, only while actually running ----
  if (state == ST_LANE || state == ST_TURN || state == ST_MANEUVER) {
    if (now - lastValidImuMs > SENSOR_TIMEOUT_MS)      triggerFailsafe("IMU");
    else if (now - lastValidUsMs[0] > SENSOR_TIMEOUT_MS) triggerFailsafe("US_L");
    else if (now - lastValidUsMs[1] > SENSOR_TIMEOUT_MS) triggerFailsafe("US_R");
    else if (now - lastValidUsMs[2] > SENSOR_TIMEOUT_MS) triggerFailsafe("US_F");
    else if (isStalling && (now - stallStartMs) > 900)   triggerFailsafe("STALL");
  }
  // Pi silent: a maneuver or a turn already owns the car, let it finish.
  // In lane mode we do NOT stop dead, we crawl straight down the corridor on
  // the ultrasonics alone - that is recoverable, an ESTOP is not.
  if (state == ST_LANE && (now - lastCmdMs) > PI_DEAD_MS) {
    triggerFailsafe("PI_LINK");
  }

  switch (state) {

    case ST_WAIT_ARM: {
      motorCoast();
      steering.write(SERVO_CENTER);
      lastValidImuMs = now;
      lastValidUsMs[0] = now; lastValidUsMs[1] = now; lastValidUsMs[2] = now;
      if (!armRequested) break;
      if (now - armWaitStartMs < ARM_SETTLE_MS) break;

      encStart = motorEncoder.read();
      encLastCtrl = motorEncoder.read() * ENCODER_SIGN;
      targetHeading = currentYaw;
      headErrInit = false; wallErrInit = false; cornerConfirm = 0;
      encAtLastCornerMM = 0.0f;
      stallGraceUntil = now + STALL_GRACE_MS;
      armRequested = false;
      state = ST_LANE;
    } break;

    case ST_LANE: {
      if (cmdMode == 4) {                       // Pi says FINISH
        steering.write(SERVO_CENTER);
        motorCoast(); desiredRPM = 0.0f;
        state = ST_FINISH;
        break;
      }
      if (cmdMode == 0) {                       // Pi says IDLE
        steering.write(SERVO_CENTER);
        setRPM(0.0f, false);
        break;
      }

      bool piLost = (now - lastCmdMs) > PI_TIMEOUT_MS;
      if (piLost) {                             // blind mode: centre and crawl
        cmdOffset = 0.0f; cmdSteerFF = 0.0f; cmdFlags = 0;
      }

      steering.write(computeLaneServo());

      float rpm = RUN_MAX_RPM * (float)cmdSpeed / 100.0f;
      if (piLost) rpm = CREEP_RPM * 2.0f;

      // our own front guard, independent of the camera
      float f = FRONT();
      if (f < cornerFrontThresholdMM()) rpm = fminf(rpm, TURN_RPM);
      if (f < FRONT_PANIC_MM && !(cmdFlags & FLAG_ALLOW_CORNER))
        rpm = fminf(rpm, CREEP_RPM);
      setRPM(rpm, false);

      int dir = 0;
      if (corners < TOTAL_CORNERS && detectCorner(dir)) beginTurn(dir);
    } break;

    case ST_TURN:     handleTurn();      break;
    case ST_MANEUVER: handleManeuver();  break;

    case ST_FINISH:
      steering.write(SERVO_CENTER);
      motorCoast();
      desiredRPM = 0.0f;
      break;

    case ST_ERROR:
      steering.write(SERVO_CENTER);
      motorCoast();
      desiredRPM = 0.0f;
      break;
  }

  if (state != ST_FINISH && state != ST_ERROR) updateMotor();
  telemetry();
}
