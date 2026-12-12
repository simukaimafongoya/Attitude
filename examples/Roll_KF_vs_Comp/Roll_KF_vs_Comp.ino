/**
 * @file Roll_KF_vs_Comp.ino
 * @brief Clean head-to-head Roll comparison between KalmanFilter and ComplementaryFilter.
 *
 * Outputs only the two sensor-fused Roll estimates (>Roll_KF and >Roll_Comp) without raw
 * accelerometer jitter or unbounded pure-gyroscope drift, making it easy to compare transient
 * response, phase lag, and steady-state smoothness directly on a serial plotter.
 */

#include <Arduino.h>
#include <Wire.h>
#include "FastIMU.h"
#include "Attitude.h"

constexpr uint8_t IMU_ADDRESS = 0x69;  // Use 0x68 if SA0 pin is pulled LOW

BMI160 imu;
calData calib = {0};
AccelData accelData;
GyroData gyroData;

// Characterized BMI160 noise parameters for Roll and Pitch
KalmanConfig rollCfg(0.000148f, 0.000006f, 0.003641f);
KalmanConfig pitchCfg(0.000481f, 0.000018f, 0.005836f);

KalmanFilter kf(rollCfg, pitchCfg);
ComplementaryFilter comp(0.95f, true);  // dt-adaptive complementary filter (tau = 0.95s)

Attitude attKF(kf);
Attitude attComp(comp);

unsigned long lastMicros = 0;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.setClock(400000);

    int err = imu.init(calib, IMU_ADDRESS);
    if (err != 0) {
        Serial.print("IMU init failed with error code: ");
        Serial.println(err);
        while (true) {
            delay(100);
        }
    }

    // Keep sensor flat and stationary during initial bias calibration
    delay(1000);
    imu.calibrateAccelGyro(&calib);
    imu.init(calib, IMU_ADDRESS);

    lastMicros = micros();
}

void loop() {
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    imu.update();
    imu.getAccel(&accelData);
    imu.getGyro(&gyroData);

    // Update both estimators
    attKF.update(accelData, gyroData, dt);
    attComp.update(accelData, gyroData, dt);

    // Print only Kalman vs. Complementary Roll angles (degrees)
    Serial.print(">Roll_KF:");   Serial.println(attKF.getFusionAngles().roll, 2);
    Serial.print(">Roll_Comp:"); Serial.println(attComp.getFusionAngles().roll, 2);

    delay(50);
}
