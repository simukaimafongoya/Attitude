#ifndef ATTITUDE_H
#define ATTITUDE_H

#include "FastIMU.h"  // Provides AccelData and GyroData structs from the BMI160 driver
#include "Filters.h"  // Provides IFilter interface, FilterFloat, GyroRates, and FusionAngles

// Alias EulerAngles to FusionAngles so Attitude and IFilter share the exact same {roll, pitch} type
using EulerAngles = FusionAngles;

/**
 * High-level 2-axis (Roll & Pitch) attitude estimator.
 *
 * Bridges raw 3D sensor readings from the BMI160 (AccelData, GyroData) to a
 * pluggable 2-axis filter (ComplementaryFilter or KalmanFilter) by:
 *   1. Computing gravity tilt angles from the accelerometer.
 *   2. Converting 3D body-frame gyro rates into true Euler angle rates.
 *   3. Maintaining standalone accelerometer, gyroscope, and fused angle outputs.
 */
class Attitude {
public:
    // Binds a concrete filter implementation (e.g., KalmanFilter or ComplementaryFilter) by reference
    explicit Attitude(IFilter& filterImpl);

    // Resets all stored angle estimates and initialization state back to zero
    void reset();

    // Runs one complete attitude estimation cycle using new IMU readings and elapsed time dt (seconds)
    void update(const AccelData& accel, const GyroData& gyro, FilterFloat dt);

    // Returns raw tilt angles (degrees) calculated solely from the accelerometer
    EulerAngles getAccAngles() const;

    // Returns angles (degrees) calculated solely by integrating Euler-transformed gyro rates
    EulerAngles getGyroAngles() const;

    // Returns the final fused Roll and Pitch estimate (degrees) produced by the active filter
    EulerAngles getFusionAngles() const;

private:
    IFilter& filter;            // Reference to the active sensor fusion filter
    EulerAngles accAngles;      // Latest gravity-derived Roll and Pitch angles (degrees)
    EulerAngles gyroAngles;     // Cumulative pure-gyroscope Roll and Pitch angles (degrees)
    EulerAngles fusionAngles;   // Latest sensor-fused Roll and Pitch angles (degrees)
    bool initialized;           // Tracks whether the first valid sensor frame has been processed
};

#endif // ATTITUDE_H