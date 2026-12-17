
/*
  Self-Balancing Robot - Arduino Nano ESP32
  =========================================
  Standalone four-state LQR controller.

  Hardware:
    - Arduino Nano ESP32
    - SparkFun ICM-20948 IMU (address 0x69)
    - DFRobot DRI0041 dual motor driver
    - 2x DFRobot FIT0277 encoder motors

  LQR states:
    x       = position (m)
    x_dot   = velocity (m/s)
    phi     = pitch angle (rad)
    phi_dot = angular velocity (rad/s)


*/

#include <Wire.h>
#include <math.h>
#include "ICM_20948.h"


// ============================================================================
// 1. PINS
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


// ============================================================================
// 2. HARDWARE SETTINGS
// ============================================================================

const bool IMU_AD0 = true;

const float WHEEL_RADIUS_M = 0.045f;

// Encoder: 663 PPR, counting both edges of channel A
const float COUNTS_PER_WHEEL_REV = 1326.0f;

// Encoder directions
const float ENC_L_SIGN = 1.0f;
const float ENC_R_SIGN = -1.0f;

// Motor directions
const bool MOTOR_L_INVERT = true;
const bool MOTOR_R_INVERT = false;

// IMU mounting directions
const float PITCH_ACCEL_SIGN = 1.0f;
const float PITCH_GYRO_SIGN = 1.0f;


// ============================================================================
// 3. LQR GAINS
// ============================================================================

const float K1 = 1.4142f;
const float K2 = 1.1618f;
const float K3 = 10.6817f;
const float K4 = 1.4732f;


// ============================================================================
// 4. MOTOR SETTINGS
// ============================================================================

// Torque-to-PWM conversion scale.
// This must be calibrated for the actual motors and driver.
const float MAX_TOTAL_WHEEL_TORQUE_NM = 1.08f;

const float MAX_MOTOR_DUTY = 1.0f;

// Leave zero until motor deadband has been measured.
const float MOTOR_MIN_DUTY = 0.0f;


// ============================================================================
// 5. CONTROL SETTINGS
// ============================================================================

const uint32_t CONTROL_PERIOD_US = 10000UL; // 100 Hz

const uint32_t VELOCITY_WINDOW_US = 50000UL;

const float COMPLEMENTARY_ALPHA = 0.98f;

const float DEG_TO_RAD_F = 0.017453292519943295f;
const float RAD_TO_DEG_F = 57.29577951308232f;


// Safety
const bool USE_FALL_CUTOFF = true;
const float FALL_ANGLE_DEG = 35.0f;

const uint32_t IMU_TIMEOUT_US = 30000UL;

// One control-loop interval before motor reversal
const uint32_t REVERSAL_DEADTIME_US = CONTROL_PERIOD_US;


// ============================================================================
// 6. GLOBAL VARIABLES
// ============================================================================

ICM_20948_I2C imu;

volatile long encCountL = 0;
volatile long encCountR = 0;

float gyroBiasDps = 0.0f;
float accelPitchOffsetRad = 0.0f;

float pitchRad = 0.0f;
float pitchRateRadS = 0.0f;

long encoderZeroL = 0;
long encoderZeroR = 0;

long velocityLastL = 0;
long velocityLastR = 0;

uint32_t velocityWindowStartUs = 0;

float linearVelocityMS = 0.0f;
float positionM = 0.0f;

// Safety fault latch
bool safetyFault = false;

// Timing
uint32_t nextControlUs = 0;
uint32_t lastControlUs = 0;
uint32_t lastImuUs = 0;
uint32_t lastPrintMs = 0;


// ============================================================================
// 7. MOTOR DIRECTION STATE
// ============================================================================

struct MotorState
{
  bool directionKnown;
  bool forward;
  bool waitingForDirection;
  bool pendingForward;
  uint32_t directionChangeUs;
};

MotorState leftMotorState = {false, true, false, true, 0};
MotorState rightMotorState = {false, true, false, true, 0};


// ============================================================================
// 8. HELPER FUNCTIONS
// ============================================================================

float clampFloat(float value, float minimum, float maximum)
{
  if (value < minimum)
    return minimum;

  if (value > maximum)
    return maximum;

  return value;
}


float wrapAngleRad(float angle)
{
  while (angle > PI)
    angle -= 2.0f * PI;

  while (angle < -PI)
    angle += 2.0f * PI;

  return angle;
}


void readEncoderCounts(long &left, long &right)
{
  noInterrupts();

  left = encCountL;
  right = encCountR;

  interrupts();
}


// ============================================================================
// 9. ENCODER INTERRUPTS
// ============================================================================

void IRAM_ATTR encoderLeftISR()
{
  bool a = digitalRead(PIN_ENC_L_A);
  bool b = digitalRead(PIN_ENC_L_B);

  encCountL += (a == b) ? 1 : -1;
}


void IRAM_ATTR encoderRightISR()
{
  bool a = digitalRead(PIN_ENC_R_A);
  bool b = digitalRead(PIN_ENC_R_B);

  encCountR += (a == b) ? 1 : -1;
}


// ============================================================================
// 10. IMU INITIALIZATION
// ============================================================================

bool imuBegin()
{
  Wire.begin();
  Wire.setClock(400000);

  imu.begin(Wire, IMU_AD0);

  if (imu.checkID() != ICM_20948_Stat_Ok)
    return false;

  const uint8_t both =
    ICM_20948_Internal_Acc |
    ICM_20948_Internal_Gyr;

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
// 11. IMU READING
// ============================================================================

bool readImu(
  float &accelYmg,
  float &accelZmg,
  float &gyroXdps
)
{
  if (!imu.dataReady())
    return false;

  imu.getAGMT();

  if (imu.status != ICM_20948_Stat_Ok)
    return false;

  accelYmg = imu.accY();
  accelZmg = imu.accZ();
  gyroXdps = imu.gyrX();

  return true;
}


// ============================================================================
// 12. IMU CALIBRATION
// ============================================================================

bool calibrateImu()
{
  const int samplesRequired = 400;

  int samples = 0;

  float gyroSum = 0.0f;
  float pitchSum = 0.0f;

  Serial.println(
    "Hold robot upright and still: calibrating IMU..."
  );

  while (samples < samplesRequired)
  {
    float ay, az, gx;

    if (readImu(ay, az, gx))
    {
      float accelPitch = atan2f(ay, az);

      gyroSum += gx;
      pitchSum += accelPitch;

      samples++;
    }

    delay(2);
  }

  gyroBiasDps = gyroSum / samplesRequired;

  accelPitchOffsetRad = pitchSum / samplesRequired;

  pitchRad = 0.0f;

  Serial.print("Gyro bias: ");
  Serial.println(gyroBiasDps, 4);

  Serial.println("IMU calibration complete.");

  return true;
}


// ============================================================================
// 13. PITCH ESTIMATION
// ============================================================================

void updatePitch(
  float accelYmg,
  float accelZmg,
  float gyroXdps,
  float dt
)
{
  float accelPitchRaw = atan2f(
    accelYmg,
    accelZmg
  );

  float accelPitch =
    PITCH_ACCEL_SIGN *
    wrapAngleRad(accelPitchRaw - accelPitchOffsetRad);

  pitchRateRadS =
    PITCH_GYRO_SIGN *
    (gyroXdps - gyroBiasDps) *
    DEG_TO_RAD_F;

  // Gyroscope integration
  pitchRad += pitchRateRadS * dt;

  // Complementary filter
  pitchRad =
    COMPLEMENTARY_ALPHA * pitchRad +
    (1.0f - COMPLEMENTARY_ALPHA) * accelPitch;

  pitchRad = wrapAngleRad(pitchRad);
}


// ============================================================================
// 14. POSITION INITIALIZATION
// ============================================================================

void zeroPositionAtCurrentLocation()
{
  readEncoderCounts(
    encoderZeroL,
    encoderZeroR
  );

  velocityLastL = encoderZeroL;
  velocityLastR = encoderZeroR;

  velocityWindowStartUs = micros();

  positionM = 0.0f;
  linearVelocityMS = 0.0f;
}


// ============================================================================
// 15. POSITION AND VELOCITY
// ============================================================================

void updateOdometry(uint32_t nowUs)
{
  long countL, countR;

  readEncoderCounts(countL, countR);

  float correctedL =
    ENC_L_SIGN * (float)(countL - encoderZeroL);

  float correctedR =
    ENC_R_SIGN * (float)(countR - encoderZeroR);

  float averageCounts =
    0.5f * (correctedL + correctedR);

  const float metresPerCount =
    (2.0f * PI * WHEEL_RADIUS_M) /
    COUNTS_PER_WHEEL_REV;

  // Position in metres
  positionM = averageCounts * metresPerCount;

  // Calculate velocity every 50 ms
  uint32_t windowElapsed =
    nowUs - velocityWindowStartUs;

  if (windowElapsed >= VELOCITY_WINDOW_US)
  {
    float leftDelta =
      ENC_L_SIGN * (float)(countL - velocityLastL);

    float rightDelta =
      ENC_R_SIGN * (float)(countR - velocityLastR);

    float averageDeltaCounts =
      0.5f * (leftDelta + rightDelta);

    float displacement =
      averageDeltaCounts * metresPerCount;

    float windowSeconds =
      windowElapsed * 1.0e-6f;

    float rawVelocity =
      displacement / windowSeconds;

    linearVelocityMS =
      0.5f * linearVelocityMS +
      0.5f * rawVelocity;

    velocityLastL = countL;
    velocityLastR = countR;

    velocityWindowStartUs = nowUs;
  }
}


// ============================================================================
// 16. MOTOR STOP
// ============================================================================

void stopOneMotor(
  int pwmPin,
  int in1Pin,
  int in2Pin
)
{
  analogWrite(pwmPin, 0);

  digitalWrite(in1Pin, LOW);
  digitalWrite(in2Pin, LOW);
}


void stopMotors()
{
  stopOneMotor(
    PIN_L_PWM,
    PIN_L_IN1,
    PIN_L_IN2
  );

  stopOneMotor(
    PIN_R_PWM,
    PIN_R_IN1,
    PIN_R_IN2
  );
}


void resetMotorDirectionStates()
{
  leftMotorState.directionKnown = false;
  leftMotorState.waitingForDirection = false;

  rightMotorState.directionKnown = false;
  rightMotorState.waitingForDirection = false;
}


// ============================================================================
// 17. INDIVIDUAL MOTOR CONTROL
// ============================================================================

void writeOneMotor(
  int pwmPin,
  int in1Pin,
  int in2Pin,
  bool invert,
  float signedCommand,
  MotorState &state,
  uint32_t nowUs
)
{
  signedCommand = clampFloat(
    signedCommand,
    -1.0f,
    1.0f
  );

  if (fabsf(signedCommand) < 0.001f)
  {
    stopOneMotor(pwmPin, in1Pin, in2Pin);

    state.waitingForDirection = false;

    return;
  }

  bool forward = signedCommand > 0.0f;

  if (invert)
    forward = !forward;

  int pwmValue =
    (int)(fabsf(signedCommand) * 255.0f);

  if (!state.directionKnown)
  {
    state.forward = forward;
    state.directionKnown = true;
  }

  if (state.waitingForDirection)
  {
    if (forward != state.pendingForward)
    {
      state.pendingForward = forward;
      state.directionChangeUs = nowUs;

      stopOneMotor(pwmPin, in1Pin, in2Pin);

      return;
    }

    if (
      (uint32_t)(nowUs - state.directionChangeUs)
      < REVERSAL_DEADTIME_US
    )
    {
      stopOneMotor(pwmPin, in1Pin, in2Pin);

      return;
    }

    state.forward = state.pendingForward;

    state.waitingForDirection = false;
  }
  else if (forward != state.forward)
  {
    state.pendingForward = forward;
    state.waitingForDirection = true;
    state.directionChangeUs = nowUs;

    stopOneMotor(pwmPin, in1Pin, in2Pin);

    return;
  }

  digitalWrite(
    in1Pin,
    state.forward ? HIGH : LOW
  );

  digitalWrite(
    in2Pin,
    state.forward ? LOW : HIGH
  );

  analogWrite(
    pwmPin,
    pwmValue
  );
}


// ============================================================================
// 18. WRITE BOTH MOTORS
// ============================================================================

void writeMotors(
  float leftCommand,
  float rightCommand,
  uint32_t nowUs
)
{
  writeOneMotor(
    PIN_L_PWM,
    PIN_L_IN1,
    PIN_L_IN2,
    MOTOR_L_INVERT,
    leftCommand,
    leftMotorState,
    nowUs
  );

  writeOneMotor(
    PIN_R_PWM,
    PIN_R_IN1,
    PIN_R_IN2,
    MOTOR_R_INVERT,
    rightCommand,
    rightMotorState,
    nowUs
  );
}


// ============================================================================
// 19. LQR CONTROLLER
// ============================================================================

float calculateLqrTorque()
{
  return -(
    K1 * positionM +
    K2 * linearVelocityMS +
    K3 * pitchRad +
    K4 * pitchRateRadS
  );
}


// ============================================================================
// 20. TORQUE TO MOTOR DUTY
// ============================================================================

float torqueToSignedDuty(float totalTorqueNm)
{
  if (MAX_TOTAL_WHEEL_TORQUE_NM <= 0.0f)
    return 0.0f;

  float command =
    totalTorqueNm / MAX_TOTAL_WHEEL_TORQUE_NM;

  command = clampFloat(
    command,
    -MAX_MOTOR_DUTY,
    MAX_MOTOR_DUTY
  );

  // Optional deadband compensation
  if (
    MOTOR_MIN_DUTY > 0.0f &&
    fabsf(command) > 0.0f
  )
  {
    float magnitude = fabsf(command);

    float corrected =
      MOTOR_MIN_DUTY +
      magnitude * (1.0f - MOTOR_MIN_DUTY);

    command = (command > 0.0f)
      ? corrected
      : -corrected;
  }

  return command;
}


// ============================================================================
// 21. SAFETY SHUTDOWN
// ============================================================================

void stopForSafetyFault(const char *reason)
{
  if (!safetyFault)
  {
    safetyFault = true;

    stopMotors();

    resetMotorDirectionStates();

    Serial.print("SAFETY STOP: ");
    Serial.println(reason);
  }
}


// ============================================================================
// 22. SETUP
// ============================================================================

void setup()
{
  Serial.begin(115200);

  delay(500);

  // Motor pins
  pinMode(PIN_L_PWM, OUTPUT);
  pinMode(PIN_L_IN1, OUTPUT);
  pinMode(PIN_L_IN2, OUTPUT);

  pinMode(PIN_R_PWM, OUTPUT);
  pinMode(PIN_R_IN1, OUTPUT);
  pinMode(PIN_R_IN2, OUTPUT);

  stopMotors();

  // Encoder pins
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);

  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_L_A),
    encoderLeftISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_R_A),
    encoderRightISR,
    CHANGE
  );

  // Initialize IMU
  if (!imuBegin())
  {
    Serial.println(
      "ERROR: ICM-20948 not detected."
    );

    while (true)
    {
      stopMotors();
      delay(100);
    }
  }

  // Calibrate IMU
  calibrateImu();

  // Initialize encoder measurements
  zeroPositionAtCurrentLocation();

  lastControlUs = micros();

  nextControlUs =
    lastControlUs + CONTROL_PERIOD_US;

  lastImuUs = lastControlUs;

  Serial.println();
  Serial.println("LQR robot ready.");
  Serial.println("Balancing starts automatically.");
}


// ============================================================================
// 23. MAIN CONTROL LOOP
// ============================================================================

void loop()
{
  const uint32_t nowUs = micros();

  // Fixed 100 Hz control loop
  if ((int32_t)(nowUs - nextControlUs) < 0)
    return;

  nextControlUs += CONTROL_PERIOD_US;

  if ((int32_t)(nowUs - nextControlUs) >= 0)
    nextControlUs = nowUs + CONTROL_PERIOD_US;

  // Calculate actual loop time
  float dt =
    (nowUs - lastControlUs) * 1.0e-6f;

  lastControlUs = nowUs;

  if (dt <= 0.0f || dt > 0.03f)
  {
    stopForSafetyFault(
      "control loop timing fault"
    );

    return;
  }

  // ------------------------------------------------------------------------
  // READ IMU
  // ------------------------------------------------------------------------

  float accelYmg;
  float accelZmg;
  float gyroXdps;

  if (readImu(accelYmg, accelZmg, gyroXdps))
  {
    lastImuUs = nowUs;

    updatePitch(
      accelYmg,
      accelZmg,
      gyroXdps,
      dt
    );
  }
  else if (
    (uint32_t)(nowUs - lastImuUs) > IMU_TIMEOUT_US
  )
  {
    stopForSafetyFault(
      "IMU data timeout"
    );

    return;
  }

  // ------------------------------------------------------------------------
  // UPDATE POSITION AND VELOCITY
  // ------------------------------------------------------------------------

  updateOdometry(nowUs);

  // ------------------------------------------------------------------------
  // FALL DETECTION
  // ------------------------------------------------------------------------

  if (
    !safetyFault &&
    USE_FALL_CUTOFF &&
    fabsf(pitchRad) > FALL_ANGLE_DEG * DEG_TO_RAD_F
  )
  {
    stopForSafetyFault(
      "fall angle exceeded"
    );
  }

  // ------------------------------------------------------------------------
  // LQR CONTROL
  // ------------------------------------------------------------------------

  if (safetyFault)
  {
    stopMotors();
  }
  else
  {
    float torqueCommandNm =
      calculateLqrTorque();

    float motorCommand =
      torqueToSignedDuty(torqueCommandNm);

    // Both wheels receive the same signed command.
    // Motor inversion accounts for mirrored mounting.

    writeMotors(
      motorCommand,
      motorCommand,
      nowUs
    );
  }

  // ------------------------------------------------------------------------
  // SERIAL MONITOR
  // ------------------------------------------------------------------------

  if (millis() - lastPrintMs >= 100)
  {
    lastPrintMs = millis();

    float pitchDeg =
      pitchRad * RAD_TO_DEG_F;

    float pitchRateDegS =
      pitchRateRadS * RAD_TO_DEG_F;

    float torque = safetyFault
      ? 0.0f
      : calculateLqrTorque();

    float duty = safetyFault
      ? 0.0f
      : torqueToSignedDuty(torque);

    Serial.printf(
      "fault:%d "
      "phi:%.4f rad (%.2f deg) "
      "phiDot:%.4f rad/s "
      "x:%.4f m "
      "xDot:%.4f m/s "
      "T:%.3f Nm "
      "duty:%.3f\n",

      safetyFault ? 1 : 0,
      pitchRad,
      pitchDeg,
      pitchRateRadS,
      positionM,
      linearVelocityMS,
      torque,
      duty
    );
  }
}
