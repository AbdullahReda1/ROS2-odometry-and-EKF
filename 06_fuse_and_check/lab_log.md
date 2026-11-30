# Fuse Wheel Odometry with the IMU & Check Result (`06_fuse_and_check`)

## 1. TF Ownership Handover (`enable_odom_tf` & `publish_tf`)

Verified the single-publisher switchover so `ekf_filter_node` exclusively broadcasts `odom -> base_link` while `diff_drive_controller` continues publishing `/diff_drive_controller/odom` as an EKF input.

| Parameter / Metric | Before Handover (`tf_before_fuse`) | After Handover (`tf_after_fuse`) | Status |
| :--- | :--- | :--- | :--- |
| `/diff_drive_controller` `enable_odom_tf` | `True` | `False` | Verified |
| `/ekf_filter_node` `publish_tf` | `False` | `True` | Verified |
| `odom -> base_link` Broadcast Rate | `50.275 Hz` (controller) | `30.244 Hz` (EKF) | Smooth handover |
| `left_wheel_link` / `right_wheel_link` Rate | `19.525 Hz` | `19.740 Hz` | Unchanged |
| `imu_link` / `caster_wheel_link` Rate | `10000.000 Hz` (static) | `10000.000 Hz` (static) | Unchanged |

### Live TF Verification (`tf2_echo odom base_link`)

* Initial `"Invalid frame ID 'odom'"` message appears briefly at startup until the EKF receives its first sensor messages and publishes `odom`.
* Smooth motion confirmed during forward drive (`x`: `0.000` -> `0.123` -> `0.251 m`, `yaw`: `-0.008°`) with zero frame flickering or jumps.

---

## 2. Straight-Line Pose Comparison (`wheel_separation_multiplier: 1.0`)

Measured all three sources simultaneously after driving straight forward `~0.25 m`:

| Source | `x` (m) | `y` (m) | `z` (m) | Yaw (deg) | Error vs. Gazebo Truth |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** (`/diff_drive_controller/odom`) | `0.2500` | `0.0000` | `0.0000` | `0.00°` | `-0.0098 m` (`x`) |
| **Filtered EKF** (`/odometry/filtered`) | `0.2508` | `-0.0000` | `0.0000` | `-0.01°` | `-0.0090 m` (`x`), `0.01°` (`yaw`) |
| **Gazebo Ground Truth** (`myrobot` in `/world/myWorld/pose/info`) | `0.2598` | `0.0000` | `0.0698` | `-0.00°` | Reference (`0.0000`) |

---

## 3. Intentional Drift Test (`wheel_separation_multiplier: 1.2`)

Set `wheel_separation_multiplier: 1.2` in `controllers.yaml` (making the wheel controller underestimate turn angles by ~17%) and spun the robot in place:

| Source | `x` (m) | `y` (m) | Quaternion `(z, w)` | Reported Yaw | Unwrapped Yaw | Error vs. Truth |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** | `0.0000` | `-0.0000` | `(0.9936, 0.1125)` | `167.08°` | `167.08°` | **`-33.90°` error** |
| **Filtered EKF** | `0.0000` | `0.0000` | `(-0.9832, 0.1823)` | `-158.99°` | `201.01°` | **`+0.03°` error** |
| **Gazebo Ground Truth** | `0.0054` | `0.0031` | `(0.9833, -0.1821)` | `200.98°` | `200.98°` | Reference (`0.00°`) |

* **Key Observation:** Because `q` and `-q` represent the exact same 3D rotation, `-158.99°` and `200.98°` differ by only **`0.03°`**. While raw wheel odometry drifted by **`33.90°`**, the EKF tracked the IMU's gyroscope (`angular_velocity.z`) and stayed locked onto the true heading.

---

## 4. Baseline Spin Verification (`wheel_separation_multiplier: 1.0`)

Restored `wheel_separation_multiplier: 1.0` in `controllers.yaml`, restarted, and repeated the spin-in-place test:

| Source | `x` (m) | `y` (m) | Quaternion `(z, w)` | Yaw (deg) | Error vs. Truth |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** | `-0.0000` | `-0.0000` | `(0.9939, 0.1101)` | `167.36°` | `-1.53°` |
| **Filtered EKF** | `-0.0000` | `-0.0000` | `(0.9953, 0.0970)` | `168.86°` | **`-0.03°`** |
| **Gazebo Ground Truth** | `0.0048` | `0.0060` | `(0.9953, 0.0968)` | `168.89°` | Reference (`0.00°`) |

---

## 5. Filtered Covariance Inspection (`/odometry/filtered`)

Extracted the `6x6` `pose.covariance` diagonal after driving and spinning:

| Diagonal Index | State Variable | Measured Value | Interpretation |
| :--- | :--- | :--- | :--- |
| `[0]` (`xx`) | Position `x` | `9.9512` | Grows continuously during motion (velocity-only integration, no global `x` anchor) |
| `[7]` (`yy`) | Position `y` | `1.5581e+08` | Large accumulated cross-track variance after spinning without global position updates |
| `[14]` (`zz`) | Position `z` | `9.9834e-07` | Clamped near zero by `two_d_mode: true` |
| `[21]` (`roll`) | Roll | `9.9669e-07` | Clamped near zero by `two_d_mode: true` |
| `[28]` (`pitch`) | Pitch | `9.9669e-07` | Clamped near zero by `two_d_mode: true` |
| `[35]` (`yaw`) | Heading `yaw` | `11.9358` | Grows over time because only `vyaw` (turn rate) is fused, not absolute `yaw` |

---
