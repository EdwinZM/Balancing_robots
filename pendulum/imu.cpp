// Snelle angle uit ruwe gyro + accelerometer (complementair filter, geen DMP)
#include <Wire.h>
#include "ICM_20948.h"
#include "imu.h"

// ---------- Instellingen ----------
#define AD0_VAL 1                    // 1 = adres 0x69, 0 = 0x68
#define KANTEL_AS_Y 0                // 1 = draaien om sensor-Y, 0 = om sensor-X
const float    RICHTING     = 1.0f;  // -1.0f als het teken verkeerd om is
const float    ANGLE_OFFSET = 90.0f; // gemeten sensorhoek als de robot rechtop staat
const uint32_t PERIODE_US   = 2000;  // 2000 us = 500 Hz
const float    TAU          = 0.5f;  // s; groter = meer vertrouwen op de gyro
const uint32_t TIMEOUT_US   = 20000; // 20 ms zonder meting = fout
const int      KAL_SAMPLES  = 1000;  // aantal metingen voor kalibratie
const float    KAL_MAX_SPREIDING = 3.0f; // graden/s; meer = sensor bewoog

// ---------- Interne variabelen (static = alleen zichtbaar in dit bestand) ----------
static ICM_20948_I2C sensor;
static float angle = 0, angularVelocity = 0, gyroBias = 0;
static uint32_t volgendeTijd = 0, vorigeMeting = 0;
static bool gestart = false;

// Leest een nieuwe meting. accAngle in graden, gyro in graden/s, g = totale versnelling
static bool lees(float &accAngle, float &gyro, float &g) {
  if (!sensor.dataReady()) return false;
  sensor.getAGMT();
  if (sensor.status != ICM_20948_Stat_Ok) return false;

  float ax = sensor.accX(), ay = sensor.accY(), az = sensor.accZ(); // milli-g
#if KANTEL_AS_Y
  accAngle = atan2f(-ax, az) * RAD_TO_DEG;
  gyro     = sensor.gyrY();
#else
  accAngle = atan2f(ay, az) * RAD_TO_DEG;
  gyro     = sensor.gyrX();
#endif
  g = sqrtf(ax * ax + ay * ay + az * az) / 1000.0f;
  return true;
}

static bool configureer() {
  const uint8_t beide = ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;
  bool ok = true;
  ok &= sensor.swReset() == ICM_20948_Stat_Ok;
  delay(50);
  ok &= sensor.sleep(false) == ICM_20948_Stat_Ok;
  ok &= sensor.lowPower(false) == ICM_20948_Stat_Ok;
  ok &= sensor.setSampleMode(beide, ICM_20948_Sample_Mode_Continuous) == ICM_20948_Stat_Ok;

  ICM_20948_fss_t bereik;
  bereik.a = gpm2;       // +-2 g
  bereik.g = dps500;     // +-500 graden/s
  ok &= sensor.setFullScale(beide, bereik) == ICM_20948_Stat_Ok;

  ICM_20948_dlpcfg_t filter;
  filter.a = acc_d111bw4_n136bw;   // ca. 111 Hz laagdoorlaat
  filter.g = gyr_d119bw5_n154bw3;  // ca. 120 Hz laagdoorlaat
  ok &= sensor.setDLPFcfg(beide, filter) == ICM_20948_Stat_Ok;
  ok &= sensor.enableDLPF(ICM_20948_Internal_Acc, true) == ICM_20948_Stat_Ok;
  ok &= sensor.enableDLPF(ICM_20948_Internal_Gyr, true) == ICM_20948_Stat_Ok;

  ICM_20948_smplrt_t rate;
  rate.a = 0;            // ca. 1,1 kHz, dus sneller dan onze lus
  rate.g = 0;
  ok &= sensor.setSampleRate(beide, rate) == ICM_20948_Stat_Ok;
  delay(100);            // sensor laten opstarten
  return ok;
}

// Meet de gyro-offset en de beginhoek terwijl de sensor stilligt
static bool kalibreer() {
  float somGyro = 0, somSin = 0, somCos = 0;
  float minG = 1e6f, maxG = -1e6f;
  int n = 0;
  uint32_t start = millis();

  while (n < KAL_SAMPLES) {
    if (millis() - start > 5000) return false;   // geen data
    float a, w, g;
    if (!lees(a, w, g)) continue;
    somGyro += w;
    somSin += sinf(a * DEG_TO_RAD);
    somCos += cosf(a * DEG_TO_RAD);
    minG = min(minG, w);
    maxG = max(maxG, w);
    n++;
    delay(2);
  }
  if (maxG - minG > KAL_MAX_SPREIDING) return false; // bewogen

  gyroBias = somGyro / n;
  angle = atan2f(somSin, somCos) * RAD_TO_DEG;
  return true;
}

bool imuBegin() {
  gestart = false;
  Wire.begin();
  Wire.setClock(400000);
  sensor.begin(Wire, AD0_VAL);
  if (sensor.checkID() != ICM_20948_Stat_Ok) return false;
  if (!configureer()) return false;
  if (!kalibreer()) return false;

  vorigeMeting = micros();
  volgendeTijd = vorigeMeting + PERIODE_US;
  angularVelocity = 0;
  gestart = true;
  return true;
}

bool imuUpdate() {
  if (!gestart) return false;
  uint32_t nu = micros();
  if ((int32_t)(nu - volgendeTijd) < 0) return false;  // nog niet aan de beurt

  float accAngle, gyro, g;
  if (!lees(accAngle, gyro, g)) return false;          // volgende keer opnieuw

  volgendeTijd += PERIODE_US;
  if ((int32_t)(nu - volgendeTijd) >= 0) volgendeTijd = nu + PERIODE_US; // niet inhalen

  float dt = (nu - vorigeMeting) * 1e-6f;              // echte tijdstap
  vorigeMeting = nu;

  angularVelocity = gyro - gyroBias;
  angle += angularVelocity * dt;                       // 1) gyro: snel

  // 2) accelerometer: langzaam corrigeren, alleen als hij vooral zwaartekracht meet
  if (g > 0.85f && g < 1.15f) {
    float fout = accAngle - angle;
    if (fout > 180.0f) fout -= 360.0f;
    if (fout < -180.0f) fout += 360.0f;
    angle += (dt / (TAU + dt)) * fout;
  }
  if (angle > 180.0f) angle -= 360.0f;
  if (angle < -180.0f) angle += 360.0f;
  return true;
}

float imuAngle() {
  float a = angle - ANGLE_OFFSET;      // rechtop = 0
  if (a > 180.0f) a -= 360.0f;         // binnen -180..180 houden
  if (a < -180.0f) a += 360.0f;
  return RICHTING * a;
}

float imuAngularVelocity() { return RICHTING * angularVelocity; }

bool imuOk() { return gestart && (micros() - vorigeMeting) < TIMEOUT_US; }