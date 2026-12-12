# Attitude

A lightweight, 3D-kinematic 2-axis (**Roll & Pitch**) attitude estimation library for Arduino and PlatformIO, bundled with decoupled **Kalman** and **dt-adaptive Complementary** filters.

## Key Features
- **3D Euler-Rate Kinematics:** Converts raw 3D body-frame angular velocities ($\omega_x, \omega_y, \omega_z$) into world-referenced Euler rates ($\dot{\phi}, \dot{\theta}$), eliminating cross-axis yaw-to-roll/pitch coupling during banked turns and steep maneuvers.
- **Native ENU / FLU (`+Z` Up) Frame:** Matches face-up IMU breakout boards directly (`accelZ = +1.0g` when flat) with zero axis remapping overhead.
- **Inbuilt Sensor Fusion Filters:** Ships with `KalmanFilter` (online gyro bias tracking + independent Roll/Pitch noise tuning) and `ComplementaryFilter` (fixed-$\alpha$ or $\Delta t$-adaptive time constant $\tau$) via the polymorphic `IFilter` interface.
- **Gimbal-Lock Protection:** Clamps Pitch to $\pm 85^\circ$ prior to $\tan(\theta)$ evaluation for numerical stability.

## Coordinate Convention (Native ENU / FLU)
| Axis | Direction (Board Face-Up) | Flat Resting Accel | Positive Rotation |
| :--- | :--- | :--- | :--- |
| **+X** | Forward | `0.0g` | `+Roll` (right side down) |
| **+Y** | Left | `0.0g` | `+Pitch` (nose up) |
| **+Z** | Up (out of top of chip) | `+1.0g` | `+Yaw` (counter-clockwise from above) |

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
