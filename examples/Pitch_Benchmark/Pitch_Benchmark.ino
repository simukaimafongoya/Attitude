/**
 * @file Pitch_Benchmark.ino
 * @brief Full Pitch-axis (theta) diagnostic benchmark comparing all estimators.
 *
 * Available Teleplot / Arduino Serial Plotter outputs for the Pitch axis (+Y left, nose up = +Pitch):
 *   - >Pitch_Acc  : Raw gravity-derived Pitch angle from accelerometer
 *   - >Pitch_Gyro : Pure Euler-integrated Pitch angle from gyroscope
 *   - >Pitch_KF   : 2-state Kalman Filter fused Pitch angle (active by default)
 *   - >Pitch_Comp : dt-adaptive Complementary Filter fused Pitch angle (active by default)
 *   - >Pitch_Bias : Online gyro Y-axis drift/bias learned by the Kalman Filter (deg/s)
 *
 * Note: Attitude::update() clamps Pitch internally to +/-85 deg before evaluating tan(theta)
 *       to prevent numerical blow-up near +/-90 deg gimbal lock.
 */

#include <Arduino.h>
#include <Wire.h>
#include "FastIMU.h"
#include "Attitude.h"  // Automatically includes Filters.h (KalmanFilter & ComplementaryFilter)

constexpr uint8_t IMU_ADDRESS = 0x69;  // Use 0x68 if SA0 pin is pulled LOW

BMI160 imu;
calData calib = {0};
AccelData accelData;
GyroData gyroData;

// Empirically characterized BMI160 noise variances (Roll vs. Pitch)
KalmanConfig rollCfg(0.000148f, 0.000006f, 0.003641f);
KalmanConfig pitchCfg(0.000481f, 0.000018f, 0.005836f);

KalmanFilter kf(rollCfg, pitchCfg);
ComplementaryFilter comp(0.95f, true);  // Dynamic dt-adaptive time constant (tau = 0.95s)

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

    // Keep the IMU flat and still during startup calibration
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

    // Update both estimators with the latest IMU frame
    attKF.update(accelData, gyroData, dt);
    attComp.update(accelData, gyroData, dt);

    // Retrieve fused Pitch estimates (degrees).
    // Uncomment accAngles / gyroAngles below if you enable their Serial.print lines.
    // EulerAngles accAngles  = attKF.getAccAngles();
    // EulerAngles gyroAngles = attKF.getGyroAngles();
    EulerAngles kfAngles   = attKF.getFusionAngles();
    EulerAngles compAngles = attComp.getFusionAngles();

    // Arduino IDE Serial Plotter tip:
    // Printing all 5 signals at the same time clutters the graph.
    // Only kfAngles.pitch and compAngles.pitch are active by default.
    // Simply uncomment the lines you want to view and comment out the rest.
    // Serial.print(">Pitch_Acc:");  Serial.println(accAngles.pitch, 2);
    // Serial.print(">Pitch_Gyro:"); Serial.println(gyroAngles.pitch, 2);
    Serial.print(">Pitch_KF:");      Serial.println(kfAngles.pitch, 2);
    Serial.print(">Pitch_Comp:");    Serial.println(compAngles.pitch, 2);
    // Serial.print(">Pitch_Bias:"); Serial.println(kf.getPitchAxis().bias, 4);

    delay(50);
}
