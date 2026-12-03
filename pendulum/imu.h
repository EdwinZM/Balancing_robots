// Wat het hoofdprogramma van de IMU mag gebruiken
#pragma once
#include <Arduino.h>

bool  imuBegin();            // start sensor + kalibreert gyro; false = mislukt
bool  imuUpdate();           // true als er een nieuwe angle berekend is
float imuAngle();            // angle in graden, rechtop = 0
float imuAngularVelocity();  // angular velocity in graden/s
bool  imuOk();               // false als er te lang geen goede meting was