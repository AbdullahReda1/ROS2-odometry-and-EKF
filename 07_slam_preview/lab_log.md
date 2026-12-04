# SLAM Readiness & Simulated `map -> odom` Preview

## 1. TF Tree Readiness Check (`view_frames -o ready_for_slam`)

Verified that the TF tree has a single root (`odom`) and includes `lidar_link` under `base_link`, with no `map` frame active before SLAM starts.

| Child Frame | Parent Frame | Update Rate | Transform Type |
| :--- | :--- | :--- | :--- |
| `base_link` | `odom` | `30.284 Hz` | Dynamic (published by `ekf_filter_node`) |
| `left_wheel_link` | `base_link` | `19.483 Hz` | Dynamic (`robot_state_publisher`) |
| `right_wheel_link` | `base_link` | `19.483 Hz` | Dynamic (`robot_state_publisher`) |
| `caster_wheel_link` | `base_link` | `10000.0 Hz` (`At time 0.0`) | Static (`robot_state_publisher`) |
| `imu_link` | `base_link` | `10000.0 Hz` (`At time 0.0`) | Static (`robot_state_publisher`) |
| `lidar_link` | `base_link` | `10000.0 Hz` (`At time 0.0`) | Static (`robot_state_publisher`) |

---

## 2. Static LiDAR Mounting Transform (`tf2_echo`)

Command: `ros2 run tf2_ros tf2_echo base_link lidar_link`

* **Translation (`[x, y, z]`):** `[-0.050, 0.000, 0.080]` m (`5 cm` behind `base_link`, `8 cm` above `base_link`).
* **Rotation (Quaternion `[x, y, z, w]`):** `[0.000, 0.000, 0.000, 1.000]` (`0.000°` RPY).
* **Significance:** Confirms `lidar_link` is accurately registered in TF2 so future SLAM scans align properly with the robot's body.

---

## 3. Temporary `/scan` Topic Verification

Temporarily enabled the `scan` bridge entry in `bridge.yaml` to verify LiDAR publishing before disabling it again to save CPU.

* **Topic & Rate (`ros2 topic hz /scan`):** Averaged `7.091 Hz` – `7.516 Hz` wall-clock rate (corresponding to the `10 Hz` sim-time sensor rate).
* **Frame ID (`ros2 topic echo /scan --once --field header.frame_id`):** Confirmed `lidar_link`, matching the static TF link above.

---

## 4. Simulated SLAM Correction (`static_transform_publisher`)

Manually injected a static `map -> odom` parent link above `odom` to simulate how SLAM shifts the odometry frame without disrupting smooth `odom -> base_link` control.

| Test Phase | Command Offset (`map -> odom`) | Observed Effect in RViz2 (`Fixed Frame: map`) |
| :--- | :--- | :--- |
| **1. Initial Offset** | `--x 0.1 --y 0.3` | `map` frame appeared; `odom` grid and robot shifted by `(0.1 m, 0.3 m)` from `map` origin while teleop driving remained smooth. |
| **2. Simulated Correction** | `--x 0.5 --y 0.3` | `odom` axes and robot jumped forward by **`+0.4 m`** (`0.5 - 0.1`) along X while local `odom -> base_link` motion remained unchanged. |

---

## 5. Filtered Covariance Growth Before vs. After Loop Drive

Command: `ros2 topic echo /odometry/filtered --once --field pose.covariance`

Because the EKF integrates velocities (`vx`, `vyaw`) without any external global anchor (`map`), position and yaw variances grow continuously during a drive loop:

| Covariance Diagonal Entry (Index) | Before Loop Drive | After Loop Drive | Interpretation |
| :--- | :--- | :--- | :--- |
| **X Variance (`[0]`)** | `57.0408` (`5.704e+01`) | `25,833,218.1` (`2.583e+07`) | Grows rapidly as heading uncertainty couples into X displacement. |
| **Y Variance (`[7]`)** | `5.5163e+11` | `6.2914e+11` | Continues expanding without an external position fix. |
| **Z Variance (`[14]`)** | `9.9834e-07` | `9.8387e-07` | Clamped near zero by `two_d_mode: true`. |
| **Yaw Variance (`[35]`)** | `61.1910` | `63.2232` | Increases steadily from `61.19` to `63.22` over the loop. |
