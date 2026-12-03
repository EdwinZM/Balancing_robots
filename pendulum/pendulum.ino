/*
  Hoofdprogramma. De sensorcode staat in imu.h / imu.cpp.
  Arduino Nano ESP32 + SparkFun ICM-20948, Qwiic: rood=3V3, zwart=GND, A4=SDA, A5=SCL
*/
#include "imu.h"

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("IMU starten, houd alles stil...");
  while (!imuBegin()) {
    Serial.println("Mislukt (bedrading, adres of beweging). Nieuwe poging...");
    delay(1000);
  }
  Serial.println("IMU klaar");
}

void loop() {
  // Zo vaak mogelijk aanroepen. Geeft 500x per seconde true.
  if (imuUpdate()) {
    float angle = imuAngle();                      // graden, rechtop = 0
    float angularVelocity = imuAngularVelocity();  // graden/s (D-term)

    // >>> Hier komt later de regelaar (encoders, PID, motoren)

    // Alleen af en toe printen, anders vertraagt de regellus
    static uint8_t teller = 0;
    if (++teller >= 25) {            // 500 Hz / 25 = 20 Hz
      teller = 0;
      Serial.printf("angle:%.2f angularVelocity:%.1f\n", angle, angularVelocity);
    }
  }

  // Veiligheid: geen verse sensordata betekent motoren uit
  if (!imuOk()) {
    // >>> hier later: motoren stoppen
  }
}