# Attitude

A lightweight, 3D-kinematic 2-axis (**Roll & Pitch**) attitude estimation library for Arduino and PlatformIO, bundled with decoupled **Kalman** and **$\Delta t$-adaptive Complementary** filters (`Filters.h` / `Filters.cpp` included internally).

---

## Key Features
- **3D Euler-Rate Kinematics:** Transforms raw 3D body-frame angular velocities ($\omega_x, \omega_y, \omega_z$) into world-referenced Euler rates ($\dot{\phi}, \dot{\theta}$), eliminating cross-axis yaw-to-roll/pitch coupling during banked turns and steep maneuvers.
- **Native ENU / FLU (`+Z` Up) Frame:** Matches face-up IMU breakout boards directly (`accelZ = +1.0g` when flat) with zero axis remapping overhead.
- **Inbuilt Sensor Fusion Filters:** Ships with `KalmanFilter` (online gyro bias tracking + independent Roll/Pitch noise tuning) and `ComplementaryFilter` (fixed-$\alpha$ or $\Delta t$-adaptive time constant $\tau$) via the polymorphic `IFilter` interface.
- **Gimbal-Lock Protection:** Clamps Pitch to $\pm 85^\circ$ prior to $\tan(\theta)$ evaluation for numerical stability.

---

## Coordinate Convention (Native ENU / FLU)

| Axis | Direction (Board Face-Up) | Flat Resting Accel | Positive Rotation |
| :--- | :--- | :--- | :--- |
| **+X** | Forward | `0.0g` | `+Roll` ($\phi$, right side down) |
| **+Y** | Left | `0.0g` | `+Pitch` ($\theta$, nose up) |
| **+Z** | Up (out of top of chip) | `+1.0g` | `+Yaw` ($\psi$, counter-clockwise from above) |

---

## API Reference: `Attitude` (`Attitude.h`)

All floating-point types use `FilterFloat` (`typedef` / `using FilterFloat = float`).

### Constructor & Public Methods

| Member | Signature | Parameters / Return | Description |
| :--- | :--- | :--- | :--- |
| **Constructor** | `Attitude(IFilter& filterImpl)` | `filterImpl`: reference to a `KalmanFilter` or `ComplementaryFilter` instance | Binds the active fusion filter and zeroes all internal angle states until the first `update()` call. |
| **`update`** | `void update(const AccelData& accel, const GyroData& gyro, FilterFloat dt)` | `accel`: 3-axis accel (`g`)<br>`gyro`: 3-axis gyro (`deg/s`)<br>`dt`: loop step (`seconds`) | Computes gravity tilt angles, snaps to gravity on frame 1, transforms body gyro rates to Euler rates, integrates gyro reference, and updates the active filter. Guards against `dt <= 0.0f` and clamps Pitch to $\pm 85^\circ$ before `tan()`. |
| **`reset`** | `void reset()` | `void` | Zeroes `accAngles`, `gyroAngles`, and `fusionAngles`, and forces first-frame gravity re-alignment on the next `update()`. |
| **`getFusionAngles`** | `EulerAngles getFusionAngles() const` | Returns `EulerAngles` (`roll`, `pitch` in `deg`) | Returns the latest sensor-fused Roll and Pitch attitude estimate. |
| **`getAccAngles`** | `EulerAngles getAccAngles() const` | Returns `EulerAngles` (`roll`, `pitch` in `deg`) | Returns the raw accelerometer-derived Roll and Pitch tilt angles from the latest frame. |
| **`getGyroAngles`** | `EulerAngles getGyroAngles() const` | Returns `EulerAngles` (`roll`, `pitch` in `deg`) | Returns cumulative pure-gyroscope Roll and Pitch angles integrated from Euler rates (useful for drift benchmarking). |

---

## API Reference: Bundled Filters (`Filters.h`)

`Attitude.h` automatically includes `Filters.h`. Both filters implement the abstract `IFilter` interface:
```cpp
virtual FusionAngles update(FilterFloat accelRoll, FilterFloat accelPitch,
                            GyroRates gyro, FilterFloat deltaTime) = 0;
```

### 1. `ComplementaryFilter`

| Member | Signature | Parameters & Booleans | Description |
| :--- | :--- | :--- | :--- |
| **Constructor** | `ComplementaryFilter(FilterFloat param = 0.95f, bool dynamic = false)` | `param` (default `0.95f`): fixed weight $\alpha \in [0, 1]$ when `dynamic == false`, or time constant $\tau$ (`seconds`) when `dynamic == true`<br>`dynamic` (`bool`, default `false`): `false` = static $\alpha$; `true` = $\Delta t$-compensated $\alpha = \frac{\tau}{\tau + \Delta t}$ | Initializes a 2-axis first-order complementary filter. Clamps $\alpha$ to `[0.0f, 1.0f]` for stability. |
| **`update`** | `FusionAngles update(FilterFloat aRoll, FilterFloat aPitch, GyroRates gyro, FilterFloat dt)` | Returns `FusionAngles` (`deg`) | Snaps to `(aRoll, aPitch)` on first call, ignores `dt <= 0.0f`, and blends gyro integration with accelerometer tilt. |
| **`reset`** | `void reset()` | `void` | Resets stored `roll` and `pitch` to `0.0f` and clears internal `initialized` flag. |

### 2. `KalmanFilter`

| Member | Signature | Parameters / Return | Description |
| :--- | :--- | :--- | :--- |
| **Default Constructor** | `KalmanFilter()` | None | Initializes both Roll and Pitch axes with default `KalmanConfig()` hardware parameters. |
| **Shared-Config Constructor** | `explicit KalmanFilter(const KalmanConfig& config_)` | `config_`: `KalmanConfig` applied to both axes | Initializes both Roll and Pitch axes with identical custom noise variances. |
| **Per-Axis Constructor** | `KalmanFilter(const KalmanConfig& rollConfig_, const KalmanConfig& pitchConfig_)` | `rollConfig_`: Roll tuning<br>`pitchConfig_`: Pitch tuning | Initializes Roll and Pitch with independent noise variances (`qAngle`, `qBias`, `rMeasure`). |
| **`setTuning` (Shared)** | `void setTuning(const KalmanConfig& newConfig)` | `newConfig`: `KalmanConfig` | Updates noise parameters for both axes at runtime without resetting state estimates. |
| **`setTuning` (Per-Axis)** | `void setTuning(const KalmanConfig& newRollConfig, const KalmanConfig& newPitchConfig)` | `newRollConfig`, `newPitchConfig` | Updates Roll and Pitch noise parameters independently at runtime. |
| **`update`** | `FusionAngles update(FilterFloat accelRoll, FilterFloat accelPitch, GyroRates gyro, FilterFloat deltaTime)` | Returns `FusionAngles` (`deg`) | Runs time-update (`predictAxis`) and measurement-update (`correctAxis`) steps for Roll and Pitch, estimating both angle and gyro bias. |
| **`reset`** | `void reset()` | `void` | Resets angle, learned gyro bias, covariance matrix `P`, and `initialized` flags for both axes. |
| **`getRollAxis`** | `const KalmanAxis& getRollAxis() const` | Returns `const KalmanAxis&` | Read-only access to Roll `angle` (`deg`), learned `bias` (`deg/s`), covariance `P`, and `initialized` state. |
| **`getPitchAxis`** | `const KalmanAxis& getPitchAxis() const` | Returns `const KalmanAxis&` | Read-only access to Pitch `angle` (`deg`), learned `bias` (`deg/s`), covariance `P`, and `initialized` state. |

---

## Required Structs, Booleans & Default Parameters

### Data Structures

| Struct | Defined In | Fields & Types | Purpose |
| :--- | :--- | :--- | :--- |
| **`AccelData`** | `FastIMU.h` | `float accelX, accelY, accelZ` (`g`) | Input 3-axis specific force passed to `Attitude::update()`. |
| **`GyroData`** | `FastIMU.h` | `float gyroX, gyroY, gyroZ` (`deg/s`) | Input 3-axis body angular rates passed to `Attitude::update()`. |
| **`EulerAngles`** | `Attitude.h` | `FilterFloat roll` (`deg`)<br>`FilterFloat pitch` (`deg`) | Returned by `getAccAngles()`, `getGyroAngles()`, and `getFusionAngles()`. |
| **`FusionAngles`** | `Filters.h` | `FilterFloat roll` (`deg`)<br>`FilterFloat pitch` (`deg`) | Output returned by `IFilter::update()`. |
| **`GyroRates`** | `Filters.h` | `FilterFloat rollRate` (`deg/s`)<br>`FilterFloat pitchRate` (`deg/s`) | World-referenced Euler angular rates passed into `IFilter::update()`. |
| **`KalmanConfig`** | `Filters.h` | `FilterFloat qAngle`<br>`FilterFloat qBias`<br>`FilterFloat rMeasure` | Process and measurement noise variances for one Kalman axis.<br>Constructors: `KalmanConfig()` and `KalmanConfig(qAngle_, qBias_, rMeasure_)`. |
| **`StateUncertainty`** | `Filters.h` | `FilterFloat angleVar = 0.01f`<br>`FilterFloat angleBiasCov = 0.0f`<br>`FilterFloat biasAngleCov = 0.0f`<br>`FilterFloat biasVar = 0.002f` | $2 \times 2$ state error covariance matrix $P$ for `[angle, gyro_bias]`. |
| **`KalmanAxis`** | `Filters.h` | `FilterFloat angle = 0.0f` (`deg`)<br>`FilterFloat bias = 0.0f` (`deg/s`)<br>`StateUncertainty P`<br>`bool initialized = false` | Complete runtime state for a single Kalman axis (`initialized` tracks whether first-sample angle seeding has occurred). |

### Default & Characterized Kalman Parameters (`KalmanConfig`)

| Parameter | Default Value (`KalmanConfig()`) | Measured Roll (BMI160) | Measured Pitch (BMI160) | Combined 2-Axis Avg | Units & Meaning |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`qAngle`** | `0.000481f` | `0.000148f` | `0.000481f` | `0.000314f` | $\text{deg}^2/\text{s}$ — Angle process noise variance |
| **`qBias`** | `0.000018f` | `0.000006f` | `0.000018f` | `0.000012f` | $(\text{deg/s})^2/\text{s}$ — Gyro bias random-walk variance |
| **`rMeasure`** | `0.005836f` | `0.003641f` | `0.005836f` | `0.004738f` | $\text{deg}^2$ — Accelerometer tilt measurement noise variance |

> **Initial Covariance (`StateUncertainty` defaults):** `angleVar = 0.01f` ($\approx 0.1^\circ$ initial angle standard deviation) and `biasVar = 0.002f` ($\approx 0.045^\circ/\text{s}$ initial bias standard deviation) allow rapid convergence on startup without bias overshoot.

---

## Installation

### PlatformIO
Add to `platformio.ini`:
```ini
lib_deps =
    https://github.com/simukaimafongoya/Attitude.git
```

### Arduino IDE
1. Download this repository as a `.ZIP` (**Code -> Download ZIP**).
2. In Arduino IDE, open **Sketch -> Include Library -> Add .ZIP Library...** and select the downloaded archive.
3. Open **File -> Examples -> Attitude -> BMI160_Teleplot**.

> **Note:** `Attitude` already bundles `Filters.h` and `Filters.cpp` internally. Only `#include <Attitude.h>` in your sketch—do not install the standalone `IMUFilters` library into the same project, or the linker will see duplicate definitions.
