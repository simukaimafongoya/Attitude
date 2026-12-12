#include "Filters.h"

/**
 * Default constructor.
 * Initializes Roll and Pitch with their respective 2-run stationary
 * hardware measurements from the BMI160 (dt ~ 0.05 s, +/-4g, 500 deg/s).
 */
KalmanFilter::KalmanFilter()
    : rollConfig(0.000148f, 0.000006f, 0.003641f),
      pitchConfig(0.000481f, 0.000018f, 0.005836f) {
}

/**
 * Shared-configuration constructor.
 * Applies a single KalmanConfig symmetrically to both Roll and Pitch axes.
 */
KalmanFilter::KalmanFilter(const KalmanConfig& config_)
    : rollConfig(config_),
      pitchConfig(config_) {
}

/**
 * Dual-axis configuration constructor.
 * Allows independent process and measurement noise tuning for Roll and Pitch.
 */
KalmanFilter::KalmanFilter(const KalmanConfig& rollConfig_, const KalmanConfig& pitchConfig_)
    : rollConfig(rollConfig_),
      pitchConfig(pitchConfig_) {
}

/**
 * Updates both axes with a single shared tuning configuration at runtime.
 */
void KalmanFilter::setTuning(const KalmanConfig& newConfig) {
    rollConfig  = newConfig;
    pitchConfig = newConfig;
}

/**
 * Updates Roll and Pitch tuning configurations independently at runtime.
 */
void KalmanFilter::setTuning(const KalmanConfig& newRollConfig, const KalmanConfig& newPitchConfig) {
    rollConfig  = newRollConfig;
    pitchConfig = newPitchConfig;
}

/**
 * Resets both filter axes (angle, learned gyro bias, covariance matrix P,
 * and initialized flags) back to their startup defaults.
 */
void KalmanFilter::reset() {
    rollAxis  = KalmanAxis{};
    pitchAxis = KalmanAxis{};
}

/**
 * Returns read-only access to the Roll axis state (angle, bias, covariance).
 */
const KalmanAxis& KalmanFilter::getRollAxis() const {
    return rollAxis;
}

/**
 * Returns read-only access to the Pitch axis state (angle, bias, covariance).
 */
const KalmanAxis& KalmanFilter::getPitchAxis() const {
    return pitchAxis;
}

/**
 * Executes one complete Predict-Correct cycle for both Roll and Pitch.
 *
 * @param accelRoll   Tilt roll angle derived from accelerometer (degrees)
 * @param accelPitch  Tilt pitch angle derived from accelerometer (degrees)
 * @param gyro        Angular rates from gyroscope (deg/s)
 * @param deltaTime   Elapsed time since the previous update (seconds)
 * @return            Filtered Roll and Pitch angles (degrees)
 */
FusionAngles KalmanFilter::update(FilterFloat accelRoll, FilterFloat accelPitch,
                                  GyroRates gyro, FilterFloat deltaTime) {
    // 1. First-sample initialization: align initial state angle directly with
    //    the accelerometer reading (x_0 = [z_0, 0]^T) to avoid startup ramp lag.
    if (!rollAxis.initialized || !pitchAxis.initialized) {
        rollAxis.angle       = accelRoll;
        rollAxis.initialized = true;

        pitchAxis.angle       = accelPitch;
        pitchAxis.initialized = true;

        return {rollAxis.angle, pitchAxis.angle};
    }

    // 2. Time-step guard: ignore zero or negative elapsed intervals to prevent
    //    erroneous integration or covariance updates.
    if (deltaTime <= 0.0f) {
        return {rollAxis.angle, pitchAxis.angle};
    }

    // 3. Time Update (Prediction): propagate angle and error covariance forward
    //    using unbiased gyroscope angular rates.
    predictAxis(rollAxis,  rollConfig,  gyro.rollRate,  deltaTime);
    predictAxis(pitchAxis, pitchConfig, gyro.pitchRate, deltaTime);

    // 4. Measurement Update (Correction): fuse accelerometer tilt measurements
    //    to correct accumulated gyro drift and refine the gyro bias estimate.
    correctAxis(rollAxis,  rollConfig,  accelRoll);
    correctAxis(pitchAxis, pitchConfig, accelPitch);

    // 5. Return the fused 2-axis attitude estimate.
    return {rollAxis.angle, pitchAxis.angle};
}

/**
 * Time Update (Prediction Step) for a single axis.
 *
 * State transition model:
 *   angle_k^- = angle_{k-1} + dt * (uGyro - bias_{k-1})
 *   bias_k^-  = bias_{k-1}
 *
 * Covariance propagation:
 *   P_k^- = A * P_{k-1} * A^T + Q * dt
 *   where A = [1, -dt; 0, 1] and Q = diag(qAngle, qBias)
 */
void KalmanFilter::predictAxis(KalmanAxis& s, const KalmanConfig& cfg,
                               FilterFloat uGyro, FilterFloat dt) {
    // 1. Predict a priori angle using bias-corrected gyroscope rate
    FilterFloat unbiasedRate = uGyro - s.bias;
    s.angle += dt * unbiasedRate;

    // 2. Compute intermediate matrix M = A * P_{k-1}
    FilterFloat Alpha   = s.P.angleVar     - (dt * s.P.biasAngleCov);
    FilterFloat Beta    = s.P.angleBiasCov - (dt * s.P.biasVar);
    FilterFloat Gamma   = s.P.biasAngleCov;
    FilterFloat Epsilon = s.P.biasVar;

    // 3. Complete P_k^- = M * A^T + Q * dt into a temporary struct so updated
    //    elements do not overwrite values still needed in the calculation.
    StateUncertainty evaluated;
    evaluated.angleVar     = Alpha - (Beta * dt) + (cfg.qAngle * dt);
    evaluated.angleBiasCov = Beta;
    evaluated.biasAngleCov = Gamma - (Epsilon * dt);
    evaluated.biasVar      = Epsilon + (cfg.qBias * dt);
    s.P = evaluated;
}

/**
 * Measurement Update (Correction Step) for a single axis.
 *
 * Observation model:
 *   zAccel = H * x_k + v_k,  where H = [1, 0] and Var(v_k) = rMeasure
 */
void KalmanFilter::correctAxis(KalmanAxis& s, const KalmanConfig& cfg, FilterFloat zAccel) {
    // 1. Compute measurement residual (innovation): y = z_k - H * x_k^-
    FilterFloat innovation = zAccel - s.angle;

    // 2. Compute innovation covariance: S = H * P_k^- * H^T + R
    FilterFloat innovationCovariance = s.P.angleVar + cfg.rMeasure;

    // Guard against division by zero if rMeasure is set to 0 and angleVar collapses
    if (innovationCovariance <= 0.0f) {
        return;
    }

    // 3. Compute optimal Kalman gain: K = P_k^- * H^T / S
    FilterFloat kAngle = s.P.angleVar     / innovationCovariance;
    FilterFloat kBias  = s.P.biasAngleCov / innovationCovariance;

    // 4. Update a posteriori state estimate: x_k = x_k^- + K * y
    s.angle += kAngle * innovation;
    s.bias  += kBias  * innovation;

    // 5. Update a posteriori error covariance: P_k = (I - K * H) * P_k^-
    //    Write into temporary struct F to avoid corrupting s.P.angleVar and
    //    s.P.angleBiasCov before they are used in the bottom row calculations.
    FilterFloat a = 1.0f - kAngle;
    FilterFloat c = -kBias;

    StateUncertainty F;
    F.angleVar     = a * s.P.angleVar;
    F.angleBiasCov = a * s.P.angleBiasCov;
    F.biasAngleCov = (c * s.P.angleVar)     + s.P.biasAngleCov;
    F.biasVar      = (c * s.P.angleBiasCov) + s.P.biasVar;
    s.P = F;
}