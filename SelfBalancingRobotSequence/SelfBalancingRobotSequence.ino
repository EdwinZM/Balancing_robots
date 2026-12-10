/*
  Self-Balancing Robot - Arduino Nano ESP32
  ------------------------------------------
  Hand translation of the LabVIEW project
  "Playthng_Self Balancing Robot Project.lvproj" (myRIO-1900).

  Every LabVIEW subVI has its own function below, with the same name and the
  same constants, so you can put the VI and the code side by side.

  Hardware
    - Arduino Nano ESP32
    - SparkFun 9DoF ICM-20948 (Qwiic, I2C, address 0x69)   replaces PmodGYRO + myRIO accelerometer
    - DC Motor Driver 2x7A (AQMH2407ND / DFRobot DRI0041 style: IN1, IN2, ENA per motor)
    - 2x DFRobot 12V motor 146 RPM with encoder (FIT0277, 663 pulses per output turn)
    - 2x DFRobot encoder adapter

  Library needed (Library Manager): "SparkFun 9DoF IMU Breakout - ICM 20948 - Arduino Library"

  SEQUENCE-ONLY VERSION: no W/A/S/D keys. The robot balances and drives the
  timed sequence on its own (forward + turns, wait 6 s, backward + turns, wait 6 s).

  Serial monitor (115200 baud), only for safety:
    x = stop motors, r = restart
  Button on D12: pause / resume the sequence (robot keeps balancing in place).
*/

#include <Wire.h>
#include "ICM_20948.h"

// ============================================================================
//  PINS  (Arduino pin names of the Nano ESP32)
// ============================================================================
// Motor driver - left motor (Motor1 on the driver)
const int PIN_L_PWM = D5;   // ENA
const int PIN_L_IN1 = D6;   // IN1
const int PIN_L_IN2 = D7;   // IN2
// Motor driver - right motor (Motor2 on the driver)
const int PIN_R_PWM = D9;   // ENB
const int PIN_R_IN1 = D10;  // IN3
const int PIN_R_IN2 = D11;  // IN4
// Encoders (A and B phase from the encoder adapters)
const int PIN_ENC_L_A = D2;
const int PIN_ENC_L_B = D3;
const int PIN_ENC_R_A = D4;
const int PIN_ENC_R_B = D8;
// Push button to GND (replaces the myRIO onboard Button)
const int PIN_BUTTON = D12;
// IMU: Qwiic cable (I2C) -> blue SDA = A4, yellow SCL = A5, red 3V3, black GND

// ============================================================================
//  SETTINGS YOU WILL PROBABLY HAVE TO CHANGE
// ============================================================================
// IMU axes, taken from your working ICM-20948 test code:
//   upright robot -> sensor Y points up, Z is the driving direction,
//   the robot tilts around sensor X (= wheel axle), angle = atan2(ay, az) - 90.
// 0 = X, 1 = Y, 2 = Z
const int   ACCEL_AXIS = 2;      // Z: horizontal, driving direction
const int   GYRO_AXIS  = 0;      // X: wheel axle
const float ACCEL_SIGN = -1.0f;  // so accel and gyro agree, same as your test code
const float GYRO_SIGN  = 1.0f;   // (flip BOTH signs together if the wheels drive the wrong way)
const int   IMU_AD0    = 1;      // 1 = address 0x69, like your test code

// Motor / encoder direction. Make both encoders count UP when the robot drives
// forward, and both motors push forward when "direction" is true.
const float ENC_L_SIGN   = 1.0f;
const float ENC_R_SIGN   = -1.0f;   // motors are mirrored, so one is usually -1
const bool  MOTOR_L_INVERT = false;
const bool  MOTOR_R_INVERT = true;  // in LabVIEW the right motor got the inverted direction

// Odometry constants from Motors-Odometry.vi. These were for the OLD encoders.
// New encoder: 663 pulses per wheel turn, we count both edges of A -> 1326 per turn.
// Re-measure: COUNTS_PER_POSITION = counts for "1 position unit" (LabVIEW used 630),
//             COUNTS_PER_TURN     = encoder difference for one full robot spin (LabVIEW used 3800).
const float COUNTS_PER_POSITION = 630.0f;
const float COUNTS_PER_TURN     = 3800.0f;

// Extra safety (not in the LabVIEW code): motors off when the robot has fallen over.
const bool  USE_FALL_CUTOFF = true;
const float FALL_ANGLE_DEG  = 40.0f;

// ============================================================================
//  CONSTANTS TAKEN FROM THE VIs
// ============================================================================
const float LOOP_DT_S = 0.010f;        // gyro was set to 100 Hz (CTRL_REG1 = 0x0F)

// Gyroscope-Scale.vi
const float GYRO_DIVIDER = 13410000.0f;   // was 6545080 (fits 500 dps); 13410000 fits 250 dps, tested on LabVIEW robot with dt 0.01
const float DT_MIN = 0.005f;           // safety limits for the measured loop time
const float DT_MAX = 0.020f;           // (LabVIEW used a fixed 0.004, measured loop is ~0.010)

// Filter-Combine Accel and Gyro.vi
const float COMBINE_ALPHA = 0.995f;
const float COMBINE_SCALE = 12000.0f;

// Accelerometer-Z Axis-Condition.vi
const float ACCEL_DIVIDER = 2048.0f;

// Filter-Ratio Add (step 10 in main VI)
const float MIX_ALPHA = 0.45f;

// Filter-PD.vi
const float KP = 6.0002f;
const float KD = 0.132f;

// Filter-Position Component.vi  (Velocity PD cluster)
const float POS_KC    = 0.7f;
const float POS_TD_S  = 0.002f * 60.0f;   // LabVIEW Td is in minutes
const bool  POS_ENABLE_DEFAULT = true;    // "Enable Position Adjustment" front panel switch

// Filter-Orientation Component.vi
const float ORIENT_KC = 0.2f;
const bool  ORIENT_ENABLE_DEFAULT = true; // "Enable Orientation Adjustment" switch

// Lag filters ("PID Lead-Lag" with gain 1, lag time 0.0001 min)
const float LAG_TAU_S = 0.0001f * 60.0f;  // = 6 ms

// Main VI: drive steps
const float ORIENT_STEP   = 0.2f;
const float POSITION_STEP = 0.0035f;

// Main VI: timed drive sequence (ms) and which "key" is pressed in each step
const uint32_t SEQ_TIME_MS[10] = {2700, 2800, 2800, 2700, 6000, 2700, 2800, 2800, 2700, 6000};
const bool SEQ_W[10] = {1, 1, 1, 1, 0, 0, 0, 0, 0, 0};
const bool SEQ_S[10] = {0, 0, 0, 0, 0, 1, 1, 1, 1, 0};
const bool SEQ_A[10] = {0, 1, 0, 0, 0, 0, 1, 0, 0, 0};
const bool SEQ_D[10] = {0, 0, 1, 0, 0, 0, 0, 1, 0, 0};

// ============================================================================
//  HELPERS
// ============================================================================
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// LabVIEW "PID Lead-Lag.vi" with lead time 0 = simple first-order lag + output limits
struct LagFilter {
  float y = 0.0f;
  float update(float x, float dt, float lo, float hi, bool reinit) {
    if (reinit) y = x;
    else        y += (dt / (LAG_TAU_S + dt)) * (x - y);
    y = clampf(y, lo, hi);
    return y;
  }
};

// ============================================================================
//  GLOBAL STATE  (the LabVIEW shift registers)
// ============================================================================
ICM_20948_I2C imu;

volatile long encCountL = 0, encCountR = 0;

LagFilter gyroLag, accelLag, posLag, orientLag, motorLag;
float combineFeedback = 0.0f;   // feedback node in Filter-Combine
float posPrevError    = 0.0f;   // for the D-part of the Velocity PD
bool  lastDirection   = false;  // Motors-Write "direction changed" check

float requestedOrientation = 0.0f;   // shift register (0,2 steps)
float requestedPosition    = 0.0f;   // shift register (0,0035 steps)
uint32_t seqStartMs = 0;             // shift register (tick count)
int      seqStep    = 9;             // shift register (starts at 9)

bool holdEnabled = false;             // must be ON, otherwise the sequence has no effect
bool seqPaused   = true;            // toggled by the Button on D12
bool lastButton  = false;
bool running     = true;
bool firstLoop   = true;             // = "reinitialize?" on iteration 0

float gyroOffsetRaw = 0.0f;          // replaces the fixed "Gyro Offset" 91


// ============================================================================
//  ENCODER INTERRUPTS  (replaces the myRIO FPGA encoder blocks)
// ============================================================================
void IRAM_ATTR isrEncL() {
  bool a = digitalRead(PIN_ENC_L_A), b = digitalRead(PIN_ENC_L_B);
  encCountL += (a == b) ? 1 : -1;
}
void IRAM_ATTR isrEncR() {
  bool a = digitalRead(PIN_ENC_R_A), b = digitalRead(PIN_ENC_R_B);
  encCountR += (a == b) ? 1 : -1;
}

// ============================================================================
//  1. Accelerometer-Z Axis-Open.vi  +  2. Gyroscope-Open.vi
// ============================================================================
// Same settings as your working ICM-20948 test code
bool imuOpen() {
  Wire.begin();
  Wire.setClock(400000);
  imu.begin(Wire, IMU_AD0);
  if (imu.checkID() != ICM_20948_Stat_Ok) return false;

  const uint8_t both = ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;
  bool ok = true;
  ok &= imu.swReset() == ICM_20948_Stat_Ok;
  delay(50);
  ok &= imu.sleep(false) == ICM_20948_Stat_Ok;
  ok &= imu.lowPower(false) == ICM_20948_Stat_Ok;
  ok &= imu.setSampleMode(both, ICM_20948_Sample_Mode_Continuous) == ICM_20948_Stat_Ok;

  ICM_20948_fss_t range;
  range.a = gpm2;          // +-2 g
  range.g = dps500;        // +-500 deg/s
  ok &= imu.setFullScale(both, range) == ICM_20948_Stat_Ok;

  ICM_20948_dlpcfg_t filter;
  filter.a = acc_d111bw4_n136bw;
  filter.g = gyr_d119bw5_n154bw3;
  ok &= imu.setDLPFcfg(both, filter) == ICM_20948_Stat_Ok;
  ok &= imu.enableDLPF(ICM_20948_Internal_Acc, true) == ICM_20948_Stat_Ok;
  ok &= imu.enableDLPF(ICM_20948_Internal_Gyr, true) == ICM_20948_Stat_Ok;

  ICM_20948_smplrt_t rate;
  rate.a = 0;              // ~1.1 kHz, faster than our 100 Hz loop
  rate.g = 0;
  ok &= imu.setSampleRate(both, rate) == ICM_20948_Stat_Ok;
  delay(100);
  return ok;
}

// ============================================================================
//  3. Gyroscope-Check Data Ready.vi  + 4. Gyroscope-Read.vi + 5. Accel Read
// ============================================================================
// Gyro comes back in "L3G4200D raw counts" (8.75 mdps per count) so all the
// LabVIEW constants (offset, 6545080 divider, 12000 scale) keep the same meaning.
bool imuRead(float &gyroRaw, float &accelG) {
  if (!imu.dataReady()) return false;              // "Data Ready?"
  imu.getAGMT();
  if (imu.status != ICM_20948_Stat_Ok) return false;
  float acc[3] = {imu.accX(), imu.accY(), imu.accZ()};   // mg
  float gyr[3] = {imu.gyrX(), imu.gyrY(), imu.gyrZ()};   // deg/s
  accelG  = ACCEL_SIGN * acc[ACCEL_AXIS] / 1000.0f;
  gyroRaw = GYRO_SIGN  * gyr[GYRO_AXIS] / 0.00875f;     // deg/s -> L3G counts
  return true;
}

// Replaces the hand-tuned "Gyro Offset = 91": measure it at start-up, robot still.
void calibrateGyro() {
  const int N = 300;
  float sum = 0, g, a;
  int n = 0;
  while (n < N) {
    if (imuRead(g, a)) { sum += -g; n++; }
    delay(2);
  }
  gyroOffsetRaw = sum / N;
}

// ============================================================================
//  Gyroscope-Condition.vi   "Zero's the gyro data and then lags the change"
// ============================================================================
float gyroCondition(float rawGyro, bool reinit) {
  float zeroed = -rawGyro - gyroOffsetRaw;               // negate, minus offset
  return gyroLag.update(zeroed, 0.008f, -5000.0f, 5000.0f, reinit);
}

// ============================================================================
//  Accelerometer-Z Axis-Condition.vi   "Limits the input, then lags it"
// ============================================================================
float accelCondition(float zValue, bool reinit) {
  float limited = -clampf(zValue, -1.0f, 1.0f);           // in range, negate
  float lagged  = accelLag.update(limited, 0.005f, -100.0f, 100.0f, reinit);
  return lagged / ACCEL_DIVIDER;
}

// ============================================================================
//  Gyroscope-Scale.vi
// ============================================================================
void gyroScale(float condGyro, float dt, float &angularVelocity, float &scaledGyro) {
  angularVelocity = condGyro / GYRO_DIVIDER;   // "Gyro Angular Velocity (Alpha')"
  scaledGyro      = angularVelocity * dt;     // measured loop time instead of fixed 0.004
}

// ============================================================================
//  Filter-Ratio Add.vi   out = alpha*HPF + (1-alpha)*LPF
// ============================================================================
float ratioAdd(float hpf, float lpf, float alpha) {
  return alpha * hpf + (1.0f - alpha) * lpf;
}

// ============================================================================
//  9. Filter-Combine Accel and Gyro.vi   (complementary filter)
// ============================================================================
float combineAccelGyro(float scaledGyro, float condAccel, bool reinit) {
  if (reinit) combineFeedback = 0.0f;
  float hpf = combineFeedback + scaledGyro;
  combineFeedback = ratioAdd(hpf, condAccel, COMBINE_ALPHA);
  return -(combineFeedback * COMBINE_SCALE);   // x 12000, negate
}

// ============================================================================
//  6. Motors-Odometry.vi
// ============================================================================
void odometry(bool resetEncoders, float &orientationDeg, float &position) {
  if (resetEncoders) { noInterrupts(); encCountL = 0; encCountR = 0; interrupts(); }
  noInterrupts();
  long l = encCountL, r = encCountR;
  interrupts();
  float L = ENC_L_SIGN * (float)l;
  float R = ENC_R_SIGN * (float)r;
  orientationDeg = (L - R) / COUNTS_PER_TURN * 360.0f;
  position       = (L / COUNTS_PER_POSITION + R / COUNTS_PER_POSITION) / 2.0f;
}

// ============================================================================
//  7. Filter-Orientation Component.vi
// ============================================================================
float orientationComponent(float measured, float requested, bool enable, bool reinit) {
  float lagged = orientLag.update(requested - measured, 0.008f, -1e6f, 1e6f, reinit);
  float out = clampf(ORIENT_KC * lagged, -10.0f, 10.0f);
  return enable ? out : 0.0f;
}

// ============================================================================
//  8. Filter-Position Component.vi   "keeps the robot centred"
// ============================================================================
float positionComponent(float measured, float requested, bool enable, bool reinit, float dt) {
  float err    = 2.0f * (requested - measured);
  float lagged = posLag.update(err, 0.01f, -100.0f, 100.0f, reinit);
  if (reinit) posPrevError = lagged;
  float deriv  = (lagged - posPrevError) / dt;
  posPrevError = lagged;
  float pd = clampf(POS_KC * (lagged + POS_TD_S * deriv), -1.0f, 1.0f);   // Velocity PD
  return enable ? -pd : 0.0f;
}

// ============================================================================
//  11. Filter-PD.vi
// ============================================================================
float filterPD(float combined, float angularVelocity) {
  return KP * combined + KD * angularVelocity;
}

// ============================================================================
//  Filter-Condition.vi   "Limits and lags the motor values"
// ============================================================================
float motorCondition(float unconditioned, bool reinit) {
  float limited = clampf(unconditioned, -3.0f, 3.0f);
  return motorLag.update(limited, 0.008f, -100.0f, 100.0f, reinit);
}

// ============================================================================
//  12. Motor-Orientation Adjustment.vi
// ============================================================================
void orientationAdjust(float motorValue, float orientAdj, float &left, float &right, bool &direction) {
  right     = fabsf(motorValue + orientAdj);
  left      = fabsf(motorValue - orientAdj);
  direction = motorValue > 0.0f;
}

// ============================================================================
//  13. Motors-Write.vi   "Direction changed -> disable motors"
// ============================================================================
static void driveOne(int pinPwm, int pinIn1, int pinIn2, bool forward, float duty, bool brake) {
  if (brake) {                         // IN1 = IN2 = 0 -> brake (driver datasheet)
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinPwm, 0);
    return;
  }
  digitalWrite(pinIn1, forward ? HIGH : LOW);
  digitalWrite(pinIn2, forward ? LOW : HIGH);
  analogWrite(pinPwm, (int)(clampf(duty, 0.0f, 1.0f) * 255.0f));
}

void motorsWrite(float left, float right, bool direction, bool reinit) {
  bool changed = (direction != lastDirection) || reinit;
  lastDirection = direction;
  bool dirL = MOTOR_L_INVERT ? !direction : direction;
  bool dirR = MOTOR_R_INVERT ? !direction : direction;
  driveOne(PIN_L_PWM, PIN_L_IN1, PIN_L_IN2, dirL, left,  changed);
  driveOne(PIN_R_PWM, PIN_R_IN1, PIN_R_IN2, dirR, right, changed);
}

void motorsStop() {
  driveOne(PIN_L_PWM, PIN_L_IN1, PIN_L_IN2, true, 0, true);
  driveOne(PIN_R_PWM, PIN_R_IN1, PIN_R_IN2, true, 0, true);
}

// ============================================================================
//  Main VI top part: timed drive sequence only
// ============================================================================
void readSerialKeys() {             // only stop / restart, no driving keys
  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c == 'x') { running = false; motorsStop(); Serial.println("STOPPED (r = restart)"); }
    if (c == 'r') { running = true; firstLoop = true; seqStartMs = millis(); seqStep = 9;
                    requestedOrientation = 0; requestedPosition = 0; Serial.println("restart"); }
  }
}

void updateSequenceAndSetpoints() {
  if (seqPaused) { seqStartMs = millis(); return; }   // hold the current spot
  uint32_t now = millis();
  if (now - seqStartMs > SEQ_TIME_MS[seqStep]) {   // time for next step?
    seqStartMs = now;
    seqStep = (seqStep + 1) % 10;
  }
  bool w = SEQ_W[seqStep];
  bool s = SEQ_S[seqStep];
  bool a = SEQ_A[seqStep];
  bool d = SEQ_D[seqStep];

  requestedOrientation += ORIENT_STEP   * ((a ? 1 : 0) - (d ? 1 : 0));
  requestedPosition    += POSITION_STEP * ((w ? 1 : 0) - (s ? 1 : 0));
}

void readButtonToggle() {           // rising edge of the Button pauses / resumes
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  if (pressed && !lastButton) {
    seqPaused = !seqPaused;
    Serial.println(seqPaused ? "sequence paused" : "sequence running");
  }
  lastButton = pressed;
}

// ============================================================================
//  SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_L_IN1, OUTPUT); pinMode(PIN_L_IN2, OUTPUT); pinMode(PIN_L_PWM, OUTPUT);
  pinMode(PIN_R_IN1, OUTPUT); pinMode(PIN_R_IN2, OUTPUT); pinMode(PIN_R_PWM, OUTPUT);
  motorsStop();

  pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, CHANGE);

  pinMode(PIN_BUTTON, INPUT_PULLUP);

  if (!imuOpen()) {
    Serial.println("IMU not found - check the Qwiic cable (SDA A4, SCL A5, 3V3, GND)");
    while (true) delay(1000);
  }
  Serial.println("Keep the robot still: measuring gyro offset...");
  calibrateGyro();
  Serial.printf("Gyro offset = %.1f (LabVIEW used 91)\n", gyroOffsetRaw);

  seqStartMs = millis();
}

// ============================================================================
//  LOOP  (the LabVIEW while loop, steps 3 - 13)
// ============================================================================
void loop() {
  static uint32_t nextUs = micros();
  static uint32_t lastPrint = 0;

  readSerialKeys();
  readButtonToggle();
  if (!running) { delay(10); return; }

  // fixed 100 Hz, like the 100 Hz gyro data-ready
  if ((int32_t)(micros() - nextUs) < 0) return;
  nextUs += (uint32_t)(LOOP_DT_S * 1e6f);

  float gyroRaw, accelG;
  if (!imuRead(gyroRaw, accelG)) return;          // "Data Not Ready" case

  // measured time since the last loop (like "Loop time (ms)" in LabVIEW)
  static uint32_t lastUs = 0;
  uint32_t nowUs = micros();
  float dt = (nowUs - lastUs) / 1e6f;
  lastUs = nowUs;
  bool reinit = firstLoop;
  if (reinit) dt = LOOP_DT_S;                  // first loop: no "last time" yet
  dt = clampf(dt, DT_MIN, DT_MAX);
  firstLoop = false;

  updateSequenceAndSetpoints();

  // 4/5: condition sensors
  float condGyro  = gyroCondition(gyroRaw, reinit);
  float condAccel = accelCondition(accelG, reinit);

  // Gyro scale
  float angVel, scaledGyro;
  gyroScale(condGyro, dt, angVel, scaledGyro);

  // 9: complementary filter
  float combined = combineAccelGyro(scaledGyro, condAccel, reinit);

  // 6: odometry
  float orientation, position;
  odometry(reinit, orientation, position);

  // 7 / 8: orientation + position components
  float orientAdj = orientationComponent(orientation, requestedOrientation,
                                         ORIENT_ENABLE_DEFAULT && holdEnabled, reinit);
  float posComp   = positionComponent(position, requestedPosition,
                                      POS_ENABLE_DEFAULT && holdEnabled, reinit, dt);

  // 10: mix balance angle with position
  float mixed = ratioAdd(combined, posComp, MIX_ALPHA);

  // 11: PD
  float motorRaw = filterPD(mixed, angVel);

  // condition motor value
  float motorDuty = motorCondition(motorRaw, reinit);

  // 12: split into left / right
  float left, right;
  bool direction;
  orientationAdjust(motorDuty, orientAdj, left, right, direction);

  // extra: fall cut-off
  float tiltDeg = combined * (ACCEL_DIVIDER / COMBINE_SCALE) * 57.29578f;
  if (USE_FALL_CUTOFF && fabsf(tiltDeg) > FALL_ANGLE_DEG) {
    motorsStop();
  } else {
    // 13: write to motors
    motorsWrite(left, right, direction, reinit);
  }

  // 10 Hz debug print (open Serial Plotter to see the lines)
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.printf("tilt:%.2f combined:%.3f motor:%.3f L:%.2f R:%.2f pos:%.3f orient:%.1f step:%d dt_ms:%.1f\n",
                  tiltDeg, combined, motorDuty, left, right, position, orientation, seqStep, dt * 1000.0f);
  }
}