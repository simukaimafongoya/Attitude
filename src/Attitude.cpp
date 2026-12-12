#include "Attitude.h"
#include <math.h>  // Provides atan2f(), sqrtf(), sinf(), cosf(), and tanf()

namespace {
    // Multiplier to convert radians returned by <math.h> trig functions into degrees (180 / pi)
    constexpr FilterFloat RAD_TO_DEG_F      = 57.2957795f;

    // Multiplier to convert degrees into radians before calling sinf(), cosf(), or tanf() (pi / 180)
    constexpr FilterFloat DEG_TO_RAD_F      = 0.0174532925f;

    // Safety ceiling on Pitch before tanf() to prevent tan(+-90 deg) -> +-infinity (gimbal lock)
    constexpr FilterFloat MAX_PITCH_TAN_DEG = 85.0f;
}

/**
 * Constructor: binds a concrete sensor fusion filter (ComplementaryFilter or KalmanFilter)
 * and zeroes all internal angle states until the first IMU sample arrives.
 */
Attitude::Attitude(IFilter& filterImpl)
    : filter(filterImpl),          // Reference to the active polymorphic IFilter implementation
      accAngles{0.0f, 0.0f},       // Initialize raw accelerometer tilt angles to 0 deg
      gyroAngles{0.0f, 0.0f},      // Initialize pure-gyroscope integrated angles to 0 deg
      fusionAngles{0.0f, 0.0f},    // Initialize sensor-fused output angles to 0 deg
      initialized(false) {         // Force first-frame gravity alignment on initial update()
}

/**
 * Resets all stored angle estimates and clears the initialization flag so the next
 * call to update() re-aligns cleanly to the sensor's resting tilt.
 */
void Attitude::reset() {
    accAngles    = {0.0f, 0.0f};   // Clear stored accelerometer tilt angles
    gyroAngles   = {0.0f, 0.0f};   // Clear cumulative pure-gyroscope angles
    fusionAngles = {0.0f, 0.0f};   // Clear stored fused attitude angles
    initialized  = false;          // Require first-sample alignment on next update()
}

/**
 * Executes one complete 2-axis (Roll & Pitch) attitude estimation cycle:
 *   1. Computes gravity-referenced Euler tilt angles from the 3-axis accelerometer.
 *   2. Snaps all angle states to gravity on the very first frame to eliminate startup lag.
 *   3. Transforms raw 3D body gyro rates (wx, wy, wz) into Euler angle rates (phi_dot, theta_dot)
 *      in the native ENU / FLU (+Z Up) coordinate frame so yaw rotation while tilted does not
 *      cause cross-axis drift or corrupt Kalman gyro bias.
 *   4. Integrates the Euler rates for the standalone gyro reference and runs the active filter.
 *
 * @param accel Latest 3-axis accelerometer readings (g) in native sensor coordinates
 * @param gyro  Latest 3-axis gyroscope readings (deg/s) in native sensor coordinates
 * @param dt    Elapsed time since the previous update call (seconds)
 */
void Attitude::update(const AccelData& accel, const GyroData& gyro, FilterFloat dt) {
    // 1. Native ENU / FLU (+Z Up): flat desk gives accelZ = +1.0g
    // Roll (phi) from lateral (Y) and vertical (Z) specific force components
    accAngles.roll  = atan2f(accel.accelY, accel.accelZ) * RAD_TO_DEG_F;

    // Pitch (theta) using horizontal magnitude sqrt(Y^2 + Z^2) so simultaneous roll does not distort pitch
    accAngles.pitch = atan2f(-accel.accelX,
                             sqrtf(accel.accelY * accel.accelY + accel.accelZ * accel.accelZ)) * RAD_TO_DEG_F;

    // 2. First-frame alignment to resting gravity tilt
    if (!initialized) {
        gyroAngles   = accAngles;  // Seed standalone gyro reference with initial gravity tilt
        fusionAngles = filter.update(accAngles.roll, accAngles.pitch, {0.0f, 0.0f}, dt);  // Seed filter state
        initialized  = true;       // Mark estimator ready for normal kinematic integration
        return;
    }

    // Guard against zero or negative time steps
    if (dt <= 0.0f) {
        return;
    }

    // 3. Native ENU / FLU Euler rate transform: body rates (deg/s) -> Euler rates (deg/s)
    FilterFloat phiDeg   = fusionAngles.roll;   // Previous frame's best Roll estimate (phi)
    FilterFloat thetaDeg = fusionAngles.pitch;  // Previous frame's best Pitch estimate (theta)

    // Clamp Pitch to +/-85 deg before tanf() to avoid numerical blow-up near +/-90 deg gimbal lock
    if (thetaDeg >  MAX_PITCH_TAN_DEG) thetaDeg =  MAX_PITCH_TAN_DEG;
    if (thetaDeg < -MAX_PITCH_TAN_DEG) thetaDeg = -MAX_PITCH_TAN_DEG;

    // Convert Roll and clamped Pitch from degrees to radians for <math.h> trig functions
    FilterFloat phiRad   = phiDeg   * DEG_TO_RAD_F;
    FilterFloat thetaRad = thetaDeg * DEG_TO_RAD_F;

    // Precompute trig ratios once to reuse across both Euler rate equations
    FilterFloat sinPhi   = sinf(phiRad);
    FilterFloat cosPhi   = cosf(phiRad);
    FilterFloat tanTheta = tanf(thetaRad);

    // Map 3D body angular velocities (wx, wy, wz) into world-referenced Euler angle rates (deg/s)
    GyroRates eulerRates;
    eulerRates.rollRate  = gyro.gyroX + (gyro.gyroY * sinPhi + gyro.gyroZ * cosPhi) * tanTheta;
    eulerRates.pitchRate = gyro.gyroY * cosPhi - gyro.gyroZ * sinPhi;

    // 4. Integrate Euler rates for standalone gyro reference and run active filter
    gyroAngles.roll  += eulerRates.rollRate  * dt;
    gyroAngles.pitch += eulerRates.pitchRate * dt;

    // Pass gravity tilt angles and Euler gyro rates into the attached Complementary or Kalman filter
    fusionAngles = filter.update(accAngles.roll, accAngles.pitch, eulerRates, dt);
}

/**
 * Returns the latest raw accelerometer-derived Roll and Pitch tilt angles (degrees).
 */
EulerAngles Attitude::getAccAngles() const {
    return accAngles;
}

/**
 * Returns the cumulative pure-gyroscope Roll and Pitch angles (degrees) integrated from Euler rates.
 */
EulerAngles Attitude::getGyroAngles() const {
    return gyroAngles;
}

/**
 * Returns the latest sensor-fused Roll and Pitch attitude estimate (degrees).
 */
EulerAngles Attitude::getFusionAngles() const {
    return fusionAngles;
}