# EKF Configuration & Verification (`robot_localization`)

**Directory:** `/mnt/ubuntu_data/ROS2/ROS2-odometry-and-EKF/05_ekf_config`
**Goal:** Verify `robot_localization` installation, run `ekf_filter_node` with `ekf.yaml`, compare `/odometry/filtered` against raw `/diff_drive_controller/odom`, and confirm `publish_tf` stays disabled (`False`).

---

## 1. Package & Executable Check

```bash
ros2 pkg prefix robot_localization
# /opt/ros/jazzy

ros2 pkg executables robot_localization
# robot_localization ekf_node
# robot_localization navsat_transform_node
# robot_localization robot_localization_listener_node
# robot_localization ukf_node
```

* **Result:** `robot_localization` is installed under `/opt/ros/jazzy` with `ekf_node` available.

---

## 2. Node, Topics & Input Covariance Verification

```bash
ros2 node list
# Active nodes include: /ekf_filter_node, /diff_drive_controller, /robot_state_publisher, /ros_gz_bridge, /rviz

ros2 topic list | grep -E "imu|odom"
# /diff_drive_controller/odom
# /imu
# /odometry/filtered

ros2 topic echo /imu --once --field angular_velocity_covariance
# [0. 0. 0. 0. 0. 0. 0. 0. 0.]
```

* **Node Name Match:** `ekf_node` was remapped to `/ekf_filter_node` (`-r __node:=ekf_filter_node`), matching the top-level YAML key in `ekf.yaml`.
* **IMU Covariance Note:** Gazebo's noiseless IMU publishes a zeroed `3x3` angular velocity covariance matrix; `diff_drive_controller` uses the updated non-zero diagonal covariances (`0.001` linear, `0.01` yaw).

---

## 3. EKF Parameters & Output Publish Rate

```bash
ros2 param get /ekf_filter_node two_d_mode
# Boolean value is: True

ros2 param get /ekf_filter_node publish_tf
# Boolean value is: False

ros2 topic hz /odometry/filtered
# average rate: ~23.1 Hz (min: 0.039s, max: 0.056s, std dev: 0.00318s)
```

* **Rate Observation:** Configured at `30.0 Hz` in simulation time (`use_sim_time: true`), measuring `~23.1 Hz` in wall-clock time due to Gazebo's simulation speed factor.

---

## 4. Raw Wheel Odometry vs. Filtered EKF Pose

After driving forward with teleop, both odometry streams were sampled:

| Source Topic                  | `x` (m)  | `y` (m)     | `z` (m) | Notes                                                               |
| :---------------------------- | :------- | :---------- | :------ | :------------------------------------------------------------------ |
| `/diff_drive_controller/odom` | `0.7492` | `2.07e-11`  | `0.0`   | Raw integrated wheel encoder dead reckoning                         |
| `/odometry/filtered`          | `0.7529` | `-2.25e-05` | `0.0`   | EKF fused output (`vx` + `vyaw` from wheels, `vyaw` from IMU)       |

* **Observation:** Both positions closely align (`~3.7 mm` difference), with `z` locked strictly to `0.0` by `two_d_mode: true`.

---

## 5. `/tf` Topic Publisher Audit

```bash
ros2 topic info /tf --verbose
# Publisher count: 3
#   1. diff_drive_controller   (Durability: TRANSIENT_LOCAL) -> Publishes odom -> base_link
#   2. robot_state_publisher   (Durability: VOLATILE)        -> Publishes moving joint transforms
#   3. ekf_filter_node         (Durability: VOLATILE)        -> Advertises /tf publisher handle, but broadcasts 0 transforms (publish_tf: False)
```

* **Important Note:** Although `ekf_filter_node` initializes a `/tf` publisher object on startup (showing `Publisher count: 3`), `ros2 param get /ekf_filter_node publish_tf` confirms **`False`**, so no duplicate `odom -> base_link` transforms are broadcast.

---
