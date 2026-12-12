/**
 * @file Roll_Benchmark.ino
 * @brief Full Roll-axis (phi) diagnostic benchmark comparing all estimators.
 *
 * Available Teleplot / Arduino Serial Plotter outputs for the Roll axis (+X forward):
 *   - >Roll_Acc  : Raw gravity-derived Roll angle from accelerometer (noisy during motion)
 *   - >Roll_Gyro : Pure Euler-integrated Roll angle from gyroscope (drifts over time)
 *   - >Roll_KF   : 2-state Kalman Filter fused Roll angle (active by default)
 *   - >Roll_Comp : dt-adaptive Complementary Filter fused Roll angle (active by default)
 *   - >Roll_Bias : Online gyro X-axis drift/bias learned by the Kalman Filter (deg/s)
 *
 * Coordinate Convention: Native ENU / FLU (+Z Up, flat desk gives accelZ = +1.0g).
 */

#include <Arduino.h>
#include <Wire.h>
#include "FastIMU.h"
#include "Attitude.h"  // Automatically includes Filters.h (KalmanFilter & ComplementaryFilter)

// I2C address of the BMI160 (0x69 when SA0 is HIGH, 0x68 when SA0 is pulled LOW)
constexpr uint8_t IMU_ADDRESS = 0x69;

BMI160 imu;
calData calib = {0};     // Stores startup accelerometer and gyroscope zero-offset calibration
AccelData accelData;     // Latest 3-axis accelerometer readings in g
GyroData gyroData;       // Latest 3-axis body gyroscope rates in deg/s

// Empirically characterized BMI160 noise variances (qAngle, qBias, rMeasure)
KalmanConfig rollCfg(0.000148f, 0.000006f, 0.003641f);
KalmanConfig pitchCfg(0.000481f, 0.000018f, 0.005836f);

// Instantiate both filters and bind each to its own Attitude kinematics wrapper
KalmanFilter kf(rollCfg, pitchCfg);
ComplementaryFilter comp(0.95f, true);  // dynamic = true -> tau = 0.95s time constant

Attitude attKF(kf);
Attitude attComp(comp);

unsigned long lastMicros = 0;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.setClock(400000);  // 400 kHz Fast Mode I2C

    // Verify sensor communication before calibration
    int err = imu.init(calib, IMU_ADDRESS);
    if (err != 0) {
        Serial.print("IMU init failed with error code: ");
        Serial.println(err);
        while (true) {
            delay(100);
        }
    }

    // Keep the IMU completely flat and stationary during startup bias calibration
    delay(1000);
    imu.calibrateAccelGyro(&calib);
    imu.init(calib, IMU_ADDRESS);

    lastMicros = micros();
}

void loop() {
    // Compute exact elapsed loop time dt in seconds
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    // Read latest 3-axis accelerometer (g) and gyroscope (deg/s) samples
    imu.update();
    imu.getAccel(&accelData);
    imu.getGyro(&gyroData);

    // Run 3D Euler-rate kinematics and sensor fusion on both estimators
    attKF.update(accelData, gyroData, dt);
    attComp.update(accelData, gyroData, dt);

    // Retrieve fused Roll estimates (degrees).
    // Uncomment accAngles / gyroAngles below if you enable their Serial.print lines.
    // EulerAngles accAngles  = attKF.getAccAngles();
    // EulerAngles gyroAngles = attKF.getGyroAngles();
    EulerAngles kfAngles   = attKF.getFusionAngles();
    EulerAngles compAngles = attComp.getFusionAngles();

    // Arduino IDE Serial Plotter tip:
    // Printing all 5 signals at the same time clutters the graph.
    // Only kfAngles.roll and compAngles.roll are active by default.
    // To view any other signal, simply uncomment its line below (and its getter above)
    // and comment out the lines you do not want to display.
    // Serial.print(">Roll_Acc:");  Serial.println(accAngles.roll, 2);
    // Serial.print(">Roll_Gyro:"); Serial.println(gyroAngles.roll, 2);
    Serial.print(">Roll_KF:");      Serial.println(kfAngles.roll, 2);
    Serial.print(">Roll_Comp:");    Serial.println(compAngles.roll, 2);
    // Serial.print(">Roll_Bias:"); Serial.println(kf.getRollAxis().bias, 4);

    delay(50);  // ~20 Hz telemetry output rate
}
