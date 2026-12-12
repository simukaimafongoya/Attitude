#pragma once

// Precision type used across all filter states, covariances, and outputs.
// Single-precision float avoids double-precision overhead on 8-bit/32-bit microcontrollers.
using FilterFloat = float;

// Fused 2-axis attitude output in degrees (native ENU/FLU convention: +Roll right, +Pitch up).
struct FusionAngles {
    FilterFloat roll;
    FilterFloat pitch;
};

// Transformed Euler angular rates in degrees/second passed into the fusion filters.
struct GyroRates {
    FilterFloat rollRate;
    FilterFloat pitchRate;
};

/**
 * Abstract interface for 2-axis sensor fusion filters.
 * Allows Attitude to swap between ComplementaryFilter and KalmanFilter polymorphically.
 */
class IFilter {
protected:
    // Protected non-virtual destructor prevents accidental deletion via base pointer
    // while avoiding virtual destructor overhead on embedded targets.
    ~IFilter() = default;

public:
    // Runs one sensor fusion update step and returns the updated Roll and Pitch angles (degrees).
    // @param accelRoll  Gravity-derived Roll tilt angle from accelerometer (degrees)
    // @param accelPitch Gravity-derived Pitch tilt angle from accelerometer (degrees)
    // @param gyro       Euler-transformed angular rates (degrees/second)
    // @param deltaTime  Elapsed time since the previous update (seconds)
    virtual FusionAngles update(FilterFloat accelRoll, FilterFloat accelPitch,
                                GyroRates gyro, FilterFloat deltaTime) = 0;
};

/**
 * First-order 2-axis Complementary Filter supporting both fixed-alpha and
 * dt-adaptive (time-constant) modes.
 */
class ComplementaryFilter : public IFilter {
public:
    // @param param   Fixed alpha weight [0..1] when dynamic=false, or time constant tau (seconds)
    //                when dynamic=true (default 0.95s -> alpha = tau / (tau + dt))
    // @param dynamic Enables dt-compensated alpha calculation to eliminate variable loop-rate lag
    explicit ComplementaryFilter(FilterFloat param = 0.95f, bool dynamic = false)
        : tuningParam(param), isDynamic(dynamic) {}

    // Resets stored angles and forces re-alignment to accelerometer tilt on the next update().
    void reset() {
        roll = 0.0f;
        pitch = 0.0f;
        initialized = false;
    }

    // Blends high-pass integrated gyro rates with low-pass accelerometer tilt angles.
    FusionAngles update(FilterFloat aRoll, FilterFloat aPitch,
                        GyroRates gyro, FilterFloat dt) override {
        // Snap immediately to initial accelerometer tilt on the first valid sample
        if (!initialized) {
            roll = aRoll;
            pitch = aPitch;
            initialized = true;
            return {roll, pitch};
        }

        // Guard against zero or negative time steps
        if (dt <= 0.0f) {
            return {roll, pitch};
        }

        // Compute filter weight alpha (either static or adapted to current loop dt)
        FilterFloat alpha = tuningParam;
        if (isDynamic) {
            alpha = (tuningParam > 0.0f) ? (tuningParam / (tuningParam + dt)) : 0.0f;
        }

        // Clamp alpha to valid [0, 1] range for stability
        if (alpha < 0.0f) alpha = 0.0f;
        if (alpha > 1.0f) alpha = 1.0f;

        // Complementary fusion: trust gyro over short intervals, accelerometer over long intervals
        roll  = alpha * (roll  + gyro.rollRate  * dt) + (1.0f - alpha) * aRoll;
        pitch = alpha * (pitch + gyro.pitchRate * dt) + (1.0f - alpha) * aPitch;
        return {roll, pitch};
    }

private:
    FilterFloat tuningParam;   // Fixed alpha [0..1] or time constant tau (seconds)
    bool isDynamic;            // True = compute alpha = tau / (tau + dt); False = use fixed alpha
    FilterFloat roll = 0.0f;   // Current Roll estimate (degrees)
    FilterFloat pitch = 0.0f;  // Current Pitch estimate (degrees)
    bool initialized = false;  // Tracks whether initial gravity alignment has occurred
};

// --- Kalman Filter Structures ---

/**
 * Process and measurement noise variance parameters for a single Kalman axis.
 * Default values are empirically derived from stationary BMI160 hardware characterization.
 */
struct KalmanConfig {
    FilterFloat qAngle;    // Process noise variance for angle state (deg^2 / s)
    FilterFloat qBias;     // Process noise variance for gyro bias random walk ((deg/s)^2 / s)
    FilterFloat rMeasure;  // Measurement noise variance of accelerometer tilt angle (deg^2)

    // Measured hardware defaults (Pitch 2-run average; combined 2-axis avg: 0.000314f, 0.000012f, 0.004738f)
    KalmanConfig()
        : qAngle(0.000481f), qBias(0.000018f), rMeasure(0.005836f) {}

    // Custom noise configuration constructor
    KalmanConfig(FilterFloat qAngle_, FilterFloat qBias_, FilterFloat rMeasure_)
        : qAngle(qAngle_), qBias(qBias_), rMeasure(rMeasure_) {}
};

/**
 * 2x2 error covariance matrix P for a single [angle, gyro_bias] state vector.
 * Initialized tightly to snap quickly to initial tilt while preventing startup bias spikes.
 */
struct StateUncertainty {
    FilterFloat angleVar     = 0.01f;   // P[0][0]: ~0.1 deg initial angle std
    FilterFloat angleBiasCov = 0.0f;    // P[0][1]: cross-covariance between angle and bias
    FilterFloat biasAngleCov = 0.0f;    // P[1][0]: cross-covariance between bias and angle
    FilterFloat biasVar      = 0.002f;  // P[1][1]: ~0.045 deg/s initial bias std
};

/**
 * Complete runtime state for one independent 2-state Kalman axis (Roll or Pitch).
 */
struct KalmanAxis {
    FilterFloat angle = 0.0f;  // Estimated Euler angle (degrees)
    FilterFloat bias  = 0.0f;  // Estimated gyroscope drift/bias (degrees/second)
    StateUncertainty P;        // Current 2x2 state error covariance matrix
    bool initialized = false;  // Tracks whether first-sample angle seeding has occurred
};

/**
 * Decoupled 2-axis (Roll & Pitch) linear Kalman Filter with online gyro bias tracking.
 * Supports shared or independent per-axis noise tuning (KalmanConfig).
 */
class KalmanFilter : public IFilter {
public:
    // Initializes both axes with default KalmanConfig noise parameters
    KalmanFilter();

    // Initializes both axes with the same custom noise configuration
    explicit KalmanFilter(const KalmanConfig& config_);

    // Initializes Roll and Pitch axes with independent hardware-tuned noise configurations
    KalmanFilter(const KalmanConfig& rollConfig_, const KalmanConfig& pitchConfig_);

    // Updates noise parameters for both Roll and Pitch axes at runtime
    void setTuning(const KalmanConfig& newConfig);

    // Updates noise parameters independently for Roll and Pitch axes at runtime
    void setTuning(const KalmanConfig& newRollConfig, const KalmanConfig& newPitchConfig);

    // Resets angle, bias, covariance P, and initialization flags for both axes
    void reset();

    // Read-only accessors for inspecting internal angle, learned bias, and covariance P
    const KalmanAxis& getRollAxis() const;
    const KalmanAxis& getPitchAxis() const;

    // Executes predict + measurement update steps for Roll and Pitch and returns fused angles
    FusionAngles update(FilterFloat accelRoll, FilterFloat accelPitch,
                        GyroRates gyro, FilterFloat deltaTime) override;

private:
    KalmanConfig rollConfig;   // Noise tuning parameters for Roll axis
    KalmanConfig pitchConfig;  // Noise tuning parameters for Pitch axis
    KalmanAxis rollAxis;       // Runtime state and covariance for Roll axis
    KalmanAxis pitchAxis;      // Runtime state and covariance for Pitch axis

    // Time-update (prediction) step: propagates angle and covariance P forward by dt
    void predictAxis(KalmanAxis& s, const KalmanConfig& cfg, FilterFloat uGyro, FilterFloat dt);

    // Measurement-update (correction) step: fuses accelerometer tilt and updates bias & P
    void correctAxis(KalmanAxis& s, const KalmanConfig& cfg, FilterFloat zAccel);
};