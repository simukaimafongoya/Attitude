/**
 * @file Complementary_Attitude.ino
 * @brief Lightweight 2-axis Complementary Filter attitude estimation example.
 *
 * Demonstrates how to use ComplementaryFilter with Attitude in dt-adaptive mode:
 *   - ComplementaryFilter(param, dynamic):
 *       * dynamic = true  : param is time constant tau (seconds), computing alpha = tau / (tau + dt)
 *                           so cutoff frequency stays constant even if loop timing varies.
 *       * dynamic = false : param is a fixed blend weight alpha in [0.0, 1.0] (e.g., 0.95f).
 *
 * Outputs Teleplot-compatible fused Roll and Pitch angles (>Roll_Comp and >Pitch_Comp).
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

// Time constant tau = 0.95s with dynamic dt compensation enabled (dynamic = true)
ComplementaryFilter comp(0.95f, true);
Attitude attitude(comp);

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

    // Run 3D Euler kinematics + Complementary filter fusion
    attitude.update(accelData, gyroData, dt);

    // Retrieve and print fused Roll and Pitch angles (degrees)
    EulerAngles angles = attitude.getFusionAngles();
    Serial.print(">Roll_Comp:");  Serial.println(angles.roll, 2);
    Serial.print(">Pitch_Comp:"); Serial.println(angles.pitch, 2);

    delay(50);
}
