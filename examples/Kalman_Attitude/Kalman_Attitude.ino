/**
 * @file Kalman_Attitude.ino
 * @brief Standalone 2-axis Kalman Filter attitude estimation example with state telemetry.
 *
 * Demonstrates how to configure KalmanFilter with per-axis noise variances (KalmanConfig),
 * fuse 3D IMU data via Attitude, and inspect associated Kalman state outputs:
 *   - >Roll_KF / >Pitch_KF       : Fused Roll and Pitch Euler angles (active by default)
 *   - >Bias_Roll / >Bias_Pitch   : Online estimated gyroscope drift/bias (deg/s)
 *   - >Var_Roll / >Var_Pitch     : Posterior angle error covariance P[0][0] (deg^2)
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

// Per-axis noise variances: KalmanConfig(qAngle, qBias, rMeasure)
// Note: You can also use KalmanFilter() with no arguments to load built-in defaults.
KalmanConfig rollCfg(0.000148f, 0.000006f, 0.003641f);
KalmanConfig pitchCfg(0.000481f, 0.000018f, 0.005836f);

KalmanFilter kf(rollCfg, pitchCfg);
Attitude attitude(kf);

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

    // Keep sensor flat and stationary during startup calibration
    delay(1000);
    imu.calibrateAccelGyro(&calib);
    imu.init(calib, IMU_ADDRESS);

    lastMicros = micros();
}

void loop() {
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    // Sample 3-axis accelerometer (g) and gyroscope (deg/s)
    imu.update();
    imu.getAccel(&accelData);
    imu.getGyro(&gyroData);

    // Run 3D Euler kinematics + 2-state Kalman prediction and correction
    attitude.update(accelData, gyroData, dt);

    // Read fused attitude angles (uncomment rState/pState below to inspect bias & variance)
    EulerAngles angles       = attitude.getFusionAngles();
    // const KalmanAxis& rState = kf.getRollAxis();
    // const KalmanAxis& pState = kf.getPitchAxis();

    // Arduino IDE Serial Plotter tip:
    // Printing all 6 signals at the same time clutters the graph.
    // Only Roll_KF and Pitch_KF are active by default.
    // Simply uncomment the bias/variance lines below (and rState/pState above) to inspect them,
    // and comment out the signals you do not want to plot.
    Serial.print(">Roll_KF:");       Serial.println(angles.roll, 2);
    Serial.print(">Pitch_KF:");      Serial.println(angles.pitch, 2);
    // Serial.print(">Bias_Roll:");  Serial.println(rState.bias, 4);
    // Serial.print(">Bias_Pitch:"); Serial.println(pState.bias, 4);
    // Serial.print(">Var_Roll:");   Serial.println(rState.P.angleVar, 5);
    // Serial.print(">Var_Pitch:");  Serial.println(pState.P.angleVar, 5);

    delay(50);
}
