#include <Arduino.h>
#include <Wire.h>
#include "FastIMU.h"
#include "Attitude.h"  // Includes Filters.h (KalmanFilter & ComplementaryFilter) automatically

constexpr uint8_t IMU_ADDRESS = 0x69;  // Use 0x68 if SA0 pin is pulled LOW

BMI160 imu;
calData calib = {0};
AccelData accelData;
GyroData gyroData;

// Empirically characterized BMI160 noise parameters (Roll vs. Pitch)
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
        Serial.print("IMU init failed with code: ");
        Serial.println(err);
        while (true) {
            delay(100);
        }
    }

    // Keep the sensor flat and still during startup bias calibration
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

    attKF.update(accelData, gyroData, dt);
    attComp.update(accelData, gyroData, dt);

    EulerAngles kfAngles   = attKF.getFusionAngles();
    EulerAngles compAngles = attComp.getFusionAngles();

    // Teleplot-compatible serial output
    Serial.print(">Roll_KF:");    Serial.println(kfAngles.roll, 2);
    Serial.print(">Roll_Comp:");  Serial.println(compAngles.roll, 2);
    Serial.print(">Pitch_KF:");   Serial.println(kfAngles.pitch, 2);
    Serial.print(">Pitch_Comp:"); Serial.println(compAngles.pitch, 2);
    Serial.print(">Bias_Roll:");  Serial.println(kf.getRollAxis().bias, 4);
    Serial.print(">Bias_Pitch:"); Serial.println(kf.getPitchAxis().bias, 4);

    delay(50);
}
