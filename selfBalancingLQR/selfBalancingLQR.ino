
/*
  Self-Balancing Robot - Arduino Nano ESP32
  ------------------------------------------
  LQR controller implementation.

  Hardware:
    - Arduino Nano ESP32
    - SparkFun 9DoF ICM-20948
    - DC Motor Driver 2x7A
    - 2x DFRobot 12V motors with encoders
    - 2x DFRobot encoder adapters

  Serial monitor (115200 baud):
    x = stop motors
    r = restart

  Button on D12: pause / resume sequence.
*/

#include <Wire.h>
#include <ctype.h>
#include "ICM_20948.h"


// ============================================================================
// PINS
// ============================================================================

// Left motor
const int PIN_L_PWM = D5;
const int PIN_L_IN1 = D6;
const int PIN_L_IN2 = D7;

// Right motor
const int PIN_R_PWM = D9;
const int PIN_R_IN1 = D10;
const int PIN_R_IN2 = D11;

// Encoders
const int PIN_ENC_L_A = D2;
const int PIN_ENC_L_B = D3;
const int PIN_ENC_R_A = D4;
const int PIN_ENC_R_B = D8;

// Push button
const int PIN_BUTTON = D12;


// ============================================================================
// SETTINGS
// ============================================================================

const int ACCEL_AXIS = 2;
const int GYRO_AXIS  = 0;

const float ACCEL_SIGN = -1.0f;
const float GYRO_SIGN = 1.0f;

const int IMU_AD0 = 1;

// Motor / encoder direction
const float ENC_L_SIGN = 1.0f;
const float ENC_R_SIGN = -1.0f;

const bool MOTOR_L_INVERT = false;
const bool MOTOR_R_INVERT = true;

// Odometry constants
const float COUNTS_PER_POSITION = 630.0f;
const float COUNTS_PER_TURN = 3800.0f;

// Safety
const bool USE_FALL_CUTOFF = true;
const float FALL_ANGLE_DEG = 40.0f;


// ============================================================================
// CONSTANTS
// ============================================================================

const float LOOP_DT_S = 0.010f;

// Gyroscope scale
const float GYRO_DIVIDER = 13410000.0f;
const float DT_MIN = 0.005f;
const float DT_MAX = 0.020f;

// Complementary filter
const float COMBINE_ALPHA = 0.995f;
const float COMBINE_SCALE = 12000.0f;

// Accelerometer
const float ACCEL_DIVIDER = 2048.0f;

// Filter ratio
const float MIX_ALPHA = 0.45f;


// ============================================================================
// LQR CONTROLLER
// ============================================================================

// State vector:
// [x, x_dot, phi, phi_dot]
//
// Control law:
// T = -(K1*x + K2*x_dot + K3*phi + K4*phi_dot)

const float K1 = 0.5774f;
const float K2 = 0.8770f;
const float K3 = 10.2926f;
const float K4 = 1.1052f;

// Maximum combined torque of both wheels at full PWM
const float MAX_TOTAL_WHEEL_TORQUE_NM = 4.94f;

// Maximum motor duty cycle
const float MAX_MOTOR_DUTY = 1.0f;

// Sensor direction corrections
const bool LQR_PHI_INVERT = false;
const bool LQR_PHI_RATE_INVERT = false;


// ============================================================================
// POSITION CONTROLLER
// ============================================================================

const float POS_KC = 0.7f;
const float POS_TD_S = 0.002f * 60.0f;

const bool POS_ENABLE_DEFAULT = true;


// ============================================================================
// ORIENTATION CONTROLLER
// ============================================================================

const float ORIENT_KC = 0.2f;
const bool ORIENT_ENABLE_DEFAULT = true;


// ============================================================================
// LAG FILTERS
// ============================================================================

const float LAG_TAU_S = 0.0001f * 60.0f;


// ============================================================================
// DRIVE STEPS
// ============================================================================

const float ORIENT_STEP = 0.2f;
const float POSITION_STEP = 0.0035f;


// ============================================================================
// TIMED DRIVE SEQUENCE
// ============================================================================

const uint32_t SEQ_TIME_MS[10] =
{
  2700, 2800, 2800, 2700, 6000,
  2700, 2800, 2800, 2700, 6000
};

const bool SEQ_W[10] =
{
  1, 1, 1, 1, 0,
  0, 0, 0, 0, 0
};

const bool SEQ_S[10] =
{
  0, 0, 0, 0, 0,
  1, 1, 1, 1, 0
};

const bool SEQ_A[10] =
{
  0, 1, 0, 0, 0,
  0, 1, 0, 0, 0
};

const bool SEQ_D[10] =
{
  0, 0, 1, 0, 0,
  0, 0, 1, 0, 0
};


// ============================================================================
// HELPERS
// ============================================================================

static float clampf(float x, float lo, float hi)
{
  return x < lo ? lo : (x > hi ? hi : x);
}


// ============================================================================
// LAG FILTER
// ============================================================================

struct LagFilter
{
  float y = 0.0f;

  float update(float x, float dt, float lo, float hi, bool reinit)
  {
    if (reinit)
      y = x;
    else
      y += (dt / (LAG_TAU_S + dt)) * (x - y);

    y = clampf(y, lo, hi);

    return y;
  }
};


// ============================================================================
// GLOBAL STATE
// ============================================================================

ICM_20948_I2C imu;

volatile long encCountL = 0;
volatile long encCountR = 0;

LagFilter gyroLag;
LagFilter accelLag;
LagFilter posLag;
LagFilter orientLag;
LagFilter motorLag;

float combineFeedback = 0.0f;

float posPrevError = 0.0f;

float requestedOrientation = 0.0f;
float requestedPosition = 0.0f;

uint32_t seqStartMs = 0;

int seqStep = 9;

bool holdEnabled = false;
bool seqPaused = true;
bool lastButton = false;
bool running = true;
bool firstLoop = true;

float gyroOffsetRaw = 0.0f;

// Independent direction tracking
bool lastDirectionL = false;
bool lastDirectionR = false;


// ============================================================================
// ENCODER INTERRUPTS
// ============================================================================

void IRAM_ATTR isrEncL()
{
  bool a = digitalRead(PIN_ENC_L_A);
  bool b = digitalRead(PIN_ENC_L_B);

  encCountL += (a == b) ? 1 : -1;
}

void IRAM_ATTR isrEncR()
{
  bool a = digitalRead(PIN_ENC_R_A);
  bool b = digitalRead(PIN_ENC_R_B);

  encCountR += (a == b) ? 1 : -1;
}


// ============================================================================
// 1. ACCELEROMETER AND GYROSCOPE OPEN
// ============================================================================

bool imuOpen()
{
  Wire.begin();
  Wire.setClock(400000);

  imu.begin(Wire, IMU_AD0);

  if (imu.checkID() != ICM_20948_Stat_Ok)
    return false;

  const uint8_t both =
    ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;

  bool ok = true;

  ok &= imu.swReset() == ICM_20948_Stat_Ok;

  delay(50);

  ok &= imu.sleep(false) == ICM_20948_Stat_Ok;
  ok &= imu.lowPower(false) == ICM_20948_Stat_Ok;

  ok &= imu.setSampleMode(
    both,
    ICM_20948_Sample_Mode_Continuous
  ) == ICM_20948_Stat_Ok;

  ICM_20948_fss_t range;

  range.a = gpm2;
  range.g = dps500;

  ok &= imu.setFullScale(
    both,
    range
  ) == ICM_20948_Stat_Ok;

  ICM_20948_dlpcfg_t filter;

  filter.a = acc_d111bw4_n136bw;
  filter.g = gyr_d119bw5_n154bw3;

  ok &= imu.setDLPFcfg(
    both,
    filter
  ) == ICM_20948_Stat_Ok;

  ok &= imu.enableDLPF(
    ICM_20948_Internal_Acc,
    true
  ) == ICM_20948_Stat_Ok;

  ok &= imu.enableDLPF(
    ICM_20948_Internal_Gyr,
    true
  ) == ICM_20948_Stat_Ok;

  ICM_20948_smplrt_t rate;

  rate.a = 0;
  rate.g = 0;

  ok &= imu.setSampleRate(
    both,
    rate
  ) == ICM_20948_Stat_Ok;

  delay(100);

  return ok;
}


// ============================================================================
// 2. GYROSCOPE AND ACCELEROMETER READ
// ============================================================================

bool imuRead(float &gyroRaw, float &accelG)
{
  if (!imu.dataReady())
    return false;

  imu.getAGMT();

  if (imu.status != ICM_20948_Stat_Ok)
    return false;

  float acc[3] =
  {
    imu.accX(),
    imu.accY(),
    imu.accZ()
  };

  float gyr[3] =
  {
    imu.gyrX(),
    imu.gyrY(),
    imu.gyrZ()
  };

  accelG =
    ACCEL_SIGN * acc[ACCEL_AXIS] / 1000.0f;

  gyroRaw =
    GYRO_SIGN * gyr[GYRO_AXIS] / 0.00875f;

  return true;
}


// ============================================================================
// 3. GYROSCOPE CALIBRATION
// ============================================================================

void calibrateGyro()
{
  const int N = 300;

  float sum = 0;
  float g, a;

  int n = 0;

  while (n < N)
  {
    if (imuRead(g, a))
    {
      sum += -g;
      n++;
    }

    delay(2);
  }

  gyroOffsetRaw = sum / N;
}


// ============================================================================
// 4. GYROSCOPE CONDITION
// ============================================================================

float gyroCondition(float rawGyro, bool reinit)
{
  float zeroed = -rawGyro - gyroOffsetRaw;

  return gyroLag.update(
    zeroed,
    0.008f,
    -5000.0f,
    5000.0f,
    reinit
  );
}


// ============================================================================
// 5. ACCELEROMETER CONDITION
// ============================================================================

float accelCondition(float zValue, bool reinit)
{
  float limited = -clampf(zValue, -1.0f, 1.0f);

  float lagged = accelLag.update(
    limited,
    0.005f,
    -100.0f,
    100.0f,
    reinit
  );

  return lagged / ACCEL_DIVIDER;
}


// ============================================================================
// 6. GYROSCOPE SCALE
// ============================================================================

void gyroScale(
  float condGyro,
  float dt,
  float &angularVelocity,
  float &scaledGyro
)
{
  angularVelocity = condGyro / GYRO_DIVIDER;

  scaledGyro = angularVelocity * dt;
}


// ============================================================================
// 7. FILTER RATIO ADD
// ============================================================================

float ratioAdd(float hpf, float lpf, float alpha)
{
  return alpha * hpf + (1.0f - alpha) * lpf;
}


// ============================================================================
// 8. COMPLEMENTARY FILTER
// ============================================================================

float combineAccelGyro(
  float scaledGyro,
  float condAccel,
  bool reinit
)
{
  if (reinit)
    combineFeedback = 0.0f;

  float hpf = combineFeedback + scaledGyro;

  combineFeedback = ratioAdd(
    hpf,
    condAccel,
    COMBINE_ALPHA
  );

  return -(combineFeedback * COMBINE_SCALE);
}


// ============================================================================
// 9. MOTORS ODOMETRY
// ============================================================================

void odometry(
  bool resetEncoders,
  float &orientationDeg,
  float &position
)
{
  if (resetEncoders)
  {
    noInterrupts();

    encCountL = 0;
    encCountR = 0;

    interrupts();
  }

  noInterrupts();

  long l = encCountL;
  long r = encCountR;

  interrupts();

  float L = ENC_L_SIGN * (float)l;
  float R = ENC_R_SIGN * (float)r;

  orientationDeg =
    (L - R) / COUNTS_PER_TURN * 360.0f;

  position =
    (L / COUNTS_PER_POSITION +
     R / COUNTS_PER_POSITION) / 2.0f;
}


// ============================================================================
// 10. ORIENTATION COMPONENT
// ============================================================================

float orientationComponent(
  float measured,
  float requested,
  bool enable,
  bool reinit
)
{
  float lagged = orientLag.update(
    requested - measured,
    0.008f,
    -1e6f,
    1e6f,
    reinit
  );

  float out = clampf(
    ORIENT_KC * lagged,
    -10.0f,
    10.0f
  );

  return enable ? out : 0.0f;
}


// ============================================================================
// 11. POSITION COMPONENT
// ============================================================================

float positionComponent(
  float measured,
  float requested,
  bool enable,
  bool reinit,
  float dt
)
{
  float err = 2.0f * (requested - measured);

  float lagged = posLag.update(
    err,
    0.01f,
    -100.0f,
    100.0f,
    reinit
  );

  if (reinit)
    posPrevError = lagged;

  float deriv = (lagged - posPrevError) / dt;

  posPrevError = lagged;

  float pd = clampf(
    POS_KC * (lagged + POS_TD_S * deriv),
    -1.0f,
    1.0f
  );

  return enable ? -pd : 0.0f;
}


// ============================================================================
// 12. LQR CONTROLLER
// ============================================================================

float lqrController(
  float position,
  float velocity,
  float phi,
  float phiDot,
  float positionReference
)
{
  float positionError = position - positionReference;

  float torque =
    -(K1 * positionError
    + K2 * velocity
    + K3 * phi
    + K4 * phiDot);

  return torque;
}


// ============================================================================
// 13. MOTOR CONDITION
// ============================================================================

float motorCondition(float unconditioned, bool reinit)
{
  // Preserve the sign of the LQR output.

  float limited = clampf(
    unconditioned,
    -MAX_MOTOR_DUTY,
    MAX_MOTOR_DUTY
  );

  return motorLag.update(
    limited,
    0.008f,
    -MAX_MOTOR_DUTY,
    MAX_MOTOR_DUTY,
    reinit
  );
}


// ============================================================================
// 14. TORQUE TO MOTOR DUTY CONVERSION
// ============================================================================

float torqueToDuty(float torque)
{
  if (MAX_TOTAL_WHEEL_TORQUE_NM <= 0.0001f)
    return 0.0f;

  // Preserve positive and negative torque.
  float duty =
    torque / MAX_TOTAL_WHEEL_TORQUE_NM;

  return clampf(
    duty,
    -MAX_MOTOR_DUTY,
    MAX_MOTOR_DUTY
  );
}


// ============================================================================
// 15. MOTOR ORIENTATION ADJUSTMENT
// ============================================================================

void orientationAdjust(
  float motorValue,
  float orientAdj,
  float &left,
  float &right
)
{
  // Each motor receives an independent signed command.
  // This preserves the direction of each wheel.

  left = clampf(
    motorValue - orientAdj,
    -1.0f,
    1.0f
  );

  right = clampf(
    motorValue + orientAdj,
    -1.0f,
    1.0f
  );
}


// ============================================================================
// 16. MOTOR WRITE
// ============================================================================

static void driveOne(
  int pinPwm,
  int pinIn1,
  int pinIn2,
  bool forward,
  float duty,
  bool brake
)
{
  if (brake)
  {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);

    analogWrite(pinPwm, 0);

    return;
  }

  digitalWrite(
    pinIn1,
    forward ? HIGH : LOW
  );

  digitalWrite(
    pinIn2,
    forward ? LOW : HIGH
  );

  analogWrite(
    pinPwm,
    (int)(clampf(duty, 0.0f, 1.0f) * 255.0f)
  );
}


// ============================================================================
// 17. INDEPENDENT LEFT / RIGHT MOTOR DIRECTIONS
// ============================================================================

void motorsWrite(
  float left,
  float right,
  bool reinit
)
{
  // Determine direction independently.
  bool forwardL = left >= 0.0f;
  bool forwardR = right >= 0.0f;

  // Detect direction changes independently.
  bool changedL =
    (forwardL != lastDirectionL) || reinit;

  bool changedR =
    (forwardR != lastDirectionR) || reinit;

  lastDirectionL = forwardL;
  lastDirectionR = forwardR;

  // Account for mirrored motor mounting.
  bool dirL =
    MOTOR_L_INVERT ? !forwardL : forwardL;

  bool dirR =
    MOTOR_R_INVERT ? !forwardR : forwardR;

  // LEFT MOTOR
  driveOne(
    PIN_L_PWM,
    PIN_L_IN1,
    PIN_L_IN2,
    dirL,
    fabsf(left),
    changedL
  );

  // RIGHT MOTOR
  driveOne(
    PIN_R_PWM,
    PIN_R_IN1,
    PIN_R_IN2,
    dirR,
    fabsf(right),
    changedR
  );
}


// ============================================================================
// 18. STOP MOTORS
// ============================================================================

void motorsStop()
{
  driveOne(
    PIN_L_PWM,
    PIN_L_IN1,
    PIN_L_IN2,
    true,
    0,
    true
  );

  driveOne(
    PIN_R_PWM,
    PIN_R_IN1,
    PIN_R_IN2,
    true,
    0,
    true
  );
}


// ============================================================================
// 19. SERIAL COMMANDS
// ============================================================================

void readSerialKeys()
{
  while (Serial.available())
  {
    char c = tolower(Serial.read());

    if (c == 'x')
    {
      running = false;

      motorsStop();

      Serial.println("STOPPED (r = restart)");
    }

    if (c == 'r')
    {
      running = true;
      firstLoop = true;

      seqStartMs = millis();
      seqStep = 9;

      requestedOrientation = 0;
      requestedPosition = 0;

      Serial.println("restart");
    }
  }
}


// ============================================================================
// 20. UPDATE SEQUENCE AND SETPOINTS
// ============================================================================

void updateSequenceAndSetpoints()
{
  if (seqPaused)
  {
    seqStartMs = millis();

    return;
  }

  uint32_t now = millis();

  if (now - seqStartMs > SEQ_TIME_MS[seqStep])
  {
    seqStartMs = now;

    seqStep = (seqStep + 1) % 10;
  }

  bool w = SEQ_W[seqStep];
  bool s = SEQ_S[seqStep];
  bool a = SEQ_A[seqStep];
  bool d = SEQ_D[seqStep];

  requestedOrientation +=
    ORIENT_STEP * ((a ? 1 : 0) - (d ? 1 : 0));

  requestedPosition +=
    POSITION_STEP * ((w ? 1 : 0) - (s ? 1 : 0));
}


// ============================================================================
// 21. BUTTON TOGGLE
// ============================================================================

void readButtonToggle()
{
  bool pressed =
    (digitalRead(PIN_BUTTON) == LOW);

  if (pressed && !lastButton)
  {
    seqPaused = !seqPaused;

    Serial.println(
      seqPaused ? "sequence paused" : "sequence running"
    );
  }

  lastButton = pressed;
}


// ============================================================================
// SETUP
// ============================================================================

void setup()
{
  Serial.begin(115200);

  delay(500);

  // Motor pins
  pinMode(PIN_L_IN1, OUTPUT);
  pinMode(PIN_L_IN2, OUTPUT);
  pinMode(PIN_L_PWM, OUTPUT);

  pinMode(PIN_R_IN1, OUTPUT);
  pinMode(PIN_R_IN2, OUTPUT);
  pinMode(PIN_R_PWM, OUTPUT);

  motorsStop();

  // Encoder pins
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);

  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_L_A),
    isrEncL,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_R_A),
    isrEncR,
    CHANGE
  );

  // Button
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // IMU
  if (!imuOpen())
  {
    Serial.println(
      "IMU not found - check Qwiic cable (SDA A4, SCL A5, 3V3, GND)"
    );

    while (true)
      delay(1000);
  }

  // Gyroscope calibration
  Serial.println(
    "Keep the robot still: measuring gyro offset..."
  );

  calibrateGyro();

  Serial.printf(
    "Gyro offset = %.1f (LabVIEW used 91)\n",
    gyroOffsetRaw
  );

  seqStartMs = millis();
}


// ============================================================================
// LOOP
// ============================================================================

void loop()
{
  static uint32_t nextUs = micros();
  static uint32_t lastPrint = 0;

  // Serial commands and button
  readSerialKeys();
  readButtonToggle();

  if (!running)
  {
    delay(10);
    return;
  }

  // Fixed 100 Hz loop
  if ((int32_t)(micros() - nextUs) < 0)
    return;

  nextUs += (uint32_t)(LOOP_DT_S * 1e6f);

  // Read IMU
  float gyroRaw;
  float accelG;

  if (!imuRead(gyroRaw, accelG))
    return;

  // Measure loop time
  static uint32_t lastUs = 0;

  uint32_t nowUs = micros();

  float dt = (nowUs - lastUs) / 1e6f;

  lastUs = nowUs;

  bool reinit = firstLoop;

  if (reinit)
    dt = LOOP_DT_S;

  dt = clampf(dt, DT_MIN, DT_MAX);

  firstLoop = false;

  // Update driving sequence
  updateSequenceAndSetpoints();


  // ========================================================================
  // SENSOR CONDITIONING
  // ========================================================================

  float condGyro = gyroCondition(
    gyroRaw,
    reinit
  );

  float condAccel = accelCondition(
    accelG,
    reinit
  );


  // ========================================================================
  // GYROSCOPE SCALE
  // ========================================================================

  float angVel;
  float scaledGyro;

  gyroScale(
    condGyro,
    dt,
    angVel,
    scaledGyro
  );


  // ========================================================================
  // COMPLEMENTARY FILTER
  // ========================================================================

  float combined = combineAccelGyro(
    scaledGyro,
    condAccel,
    reinit
  );


  // ========================================================================
  // CONVERT SENSOR VALUES TO LQR STATES
  // ========================================================================

  // Pitch angle in radians
  float phi =
    combined * (ACCEL_DIVIDER / COMBINE_SCALE);

  // Pitch angular velocity
  float phiDot =
    -angVel * ACCEL_DIVIDER;

  if (LQR_PHI_INVERT)
    phi = -phi;

  if (LQR_PHI_RATE_INVERT)
    phiDot = -phiDot;


  // ========================================================================
  // ODOMETRY
  // ========================================================================

  float orientation;
  float position;

  odometry(
    reinit,
    orientation,
    position
  );


  // ========================================================================
  // POSITION VELOCITY
  // ========================================================================

  static float previousPosition = 0.0f;

  float xDot = 0.0f;

  if (reinit)
  {
    previousPosition = position;
  }
  else
  {
    xDot = (position - previousPosition) / dt;
    previousPosition = position;
  }


  // ========================================================================
  // ORIENTATION COMPONENT
  // ========================================================================

  float orientAdj = orientationComponent(
    orientation,
    requestedOrientation,
    ORIENT_ENABLE_DEFAULT && holdEnabled,
    reinit
  );


  // ========================================================================
  // LQR CONTROLLER
  // ========================================================================

  float torqueCommand = lqrController(
    position,
    xDot,
    phi,
    phiDot,
    requestedPosition
  );


  // ========================================================================
  // TORQUE TO MOTOR DUTY
  // ========================================================================

  float dutyRaw = torqueToDuty(
    torqueCommand
  );


  // ========================================================================
  // MOTOR CONDITIONING
  // ========================================================================

  float motorDuty = motorCondition(
    dutyRaw,
    reinit
  );


  // ========================================================================
  // LEFT / RIGHT MOTOR SPLIT
  // ========================================================================

  float left;
  float right;

  orientationAdjust(
    motorDuty,
    orientAdj,
    left,
    right
  );


  // ========================================================================
  // FALL CUTOFF
  // ========================================================================

  float tiltDeg =
    phi * 57.29578f;

  if (USE_FALL_CUTOFF &&
      fabsf(tiltDeg) > FALL_ANGLE_DEG)
  {
    motorsStop();
  }
  else
  {
    motorsWrite(
      left,
      right,
      reinit
    );
  }


  // ========================================================================
  // DEBUG PRINT (10 Hz)
  // ========================================================================

  if (millis() - lastPrint > 100)
  {
    lastPrint = millis();

    Serial.printf(
      "tilt:%.2f phiDot:%.3f "
      "torque:%.3f motor:%.3f "
      "L:%.2f R:%.2f "
      "dirL:%s dirR:%s "
      "pos:%.3f orient:%.1f "
      "step:%d dt_ms:%.1f\n",

      tiltDeg,
      phiDot,
      torqueCommand,
      motorDuty,
      left,
      right,
      (left >= 0.0f) ? "FORWARD" : "REVERSE",
      (right >= 0.0f) ? "FORWARD" : "REVERSE",
      position,
      orientation,
      seqStep,
      dt * 1000.0f
    );
  }
}
