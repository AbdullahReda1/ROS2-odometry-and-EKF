# Fusing Wheel Odometry with the IMU

**Goal:** Hand over ownership of the `odom -> base_link` transform from `diff_drive_controller` to `ekf_filter_node` (`robot_localization`), launch the EKF alongside the simulation, and validate the fused pose and uncertainty against raw wheel odometry and Gazebo ground truth.

---

## 1. TF Ownership Handover (Single-Publisher Rule)

Following the **single-publisher-per-link rule** from Session 3, two configuration switches must be flipped together when the EKF takes over `odom -> base_link`:

| Switch | File | Before (Session 5) | After (Session 6) | Why Both Change Together |
| :--- | :--- | :--- | :--- | :--- |
| `publish_tf` | `ekf.yaml` | `false` | **`true`** | EKF now broadcasts `odom -> base_link` at `30 Hz` (sim time). |
| `enable_odom_tf` | `controllers.yaml` | `true` | **`false`** | Controller stops broadcasting TF so the robot never flickers/jumps, while still publishing `/diff_drive_controller/odom` as an EKF input. |

### Updated Data Flow

```text
wheels  --> diff_drive_controller --> /diff_drive_controller/odom --+
                                                                    +--> ekf_filter_node --> /odometry/filtered
IMU     --> ros_gz_bridge ----------> /imu -------------------------+                   \--> TF: odom -> base_link
```

* **Why `world_frame` stays `odom`:** Setting `world_frame: odom` makes `ekf_filter_node` publish `odom -> base_link`. Setting it to `map` would make it attempt to publish `map -> odom`, which is reserved for SLAM (Session 7).
* **Startup behavior:** Because `ekf_filter_node` is now launched inside `bringup.launch.py`, the `odom` frame appears in RViz2 as soon as the EKF receives its first `/diff_drive_controller/odom` and `/imu` messages.

---

## 2. Comparing the Three Pose Sources

Because `myrobot` spawns at `(x = 0, y = 0, yaw = 0)` facing forward, the Gazebo world frame and the ROS `odom` frame share the same origin, allowing direct comparison:

| Source | ROS / Gazebo Topic | What It Represents |
| :--- | :--- | :--- |
| **Raw Odometry** | `/diff_drive_controller/odom` | Wheel encoders only (`diff_drive_controller`). |
| **Filtered Odometry** | `/odometry/filtered` | Fused wheel velocities (`vx`, `vyaw`) + IMU gyro (`vyaw`). |
| **Gazebo Truth** | `/world/myWorld/pose/info` (`name: "myrobot"`) | Exact physics-engine pose in Gazebo. |

### Quaternion-to-Yaw Conversion (Planar Robot)

For a 2D robot where roll and pitch are ~0, yaw in degrees is computed from quaternion components $(z, w)$ via:
$$\text{yaw}_{\text{deg}} = \text{degrees}\big(2 \cdot \text{atan2}(z, w)\big)$$

*(Note: Angles near $\pm 180^\circ$ wrap around—for example, $-158.99^\circ + 360^\circ = 201.01^\circ$.)*

---

## 3. Verified Lab Results & Intentional Drift Experiment

### A. TF Tree Rate Shift (`view_frames` & `tf2_echo`)

* **Before (`tf_before_fuse.pdf`):** `odom -> base_link` published at **`50.275 Hz`** (sim time) by `diff_drive_controller`.
* **After (`tf_after_fuse.pdf`):** `odom -> base_link` published at **`30.244 Hz`** (sim time) by `ekf_filter_node`, with smooth transitions confirmed via `ros2 run tf2_ros tf2_echo odom base_link`.

### B. Straight-Line Drive (`wheel_separation_multiplier: 1.0`)

| Source | `x` (m) | `y` (m) | Yaw (`deg`) | Error vs. Gazebo Truth |
| :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** | `0.2500` | `0.0000` | `0.00°` | `-0.0098 m` |
| **Filtered EKF** | `0.2508` | `-0.0000` | `-0.01°` | `-0.0090 m` |
| **Gazebo Truth** | `0.2598` | `0.0000` | `-0.00°` | — (Reference) |

### C. Intentional Wheel Error Test (`wheel_separation_multiplier: 1.2`)

Setting `wheel_separation_multiplier: 1.2` in `controllers.yaml` makes `diff_drive_controller` overestimate wheel separation by 20%, causing its calculated turn rate to underestimate true rotation by ~17% (`1 / 1.2 = 83.3%`).

| Source | Raw Yaw Output | Unwrapped Yaw (`0°..360°`) | Error vs. Gazebo Truth | Why It Happened |
| :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** | `167.08°` | `167.08°` | **`-33.90°`** | Underestimated turn rate due to the `1.2` wheel separation error. |
| **Filtered EKF** | `-158.99°` | **`201.01°`** | **`+0.03°`** | Trusted the IMU's noise-free gyroscope (`angular_velocity.z`), correcting the wheel error. |
| **Gazebo Truth** | `200.98°` | `200.98°` | — | True simulated rotation (`167.08° / 200.98° = 83.1%`, matching `1 / 1.2`). |

### D. Baseline Recovery (`wheel_separation_multiplier` restored to `1.0`)

| Source | `x` (m) | `y` (m) | Yaw (`deg`) | Error vs. Gazebo Truth |
| :--- | :--- | :--- | :--- | :--- |
| **Raw Odometry** | `0.0000` | `0.0000` | `167.36°` | `-1.53°` |
| **Filtered EKF** | `0.0000` | `0.0000` | **`168.86°`** | **`-0.03°`** |
| **Gazebo Truth** | `0.0048` | `0.0060` | `168.89°` | — |

---

## 4. Understanding Growing Covariance (`pose.covariance`)

Inspecting `/odometry/filtered` (`pose.covariance`) after driving and spinning showed non-zero diagonal variances:

* **Index `0` (`xx` position variance):** `9.9512` $\text{m}^2$
* **Index `7` (`yy` position variance):** `1.5581e+08` $\text{m}^2$
* **Index `35` (`yaw` orientation variance):** `11.9358` $\text{rad}^2$

**Why uncertainty keeps growing:** Every EKF `Predict` step adds process noise uncertainty. Because both wheel odometry (`vx`, `vyaw`) and the IMU (`vyaw`) provide only **velocity** measurements—with zero absolute position (`x`, `y`) or global yaw corrections—position and heading covariances grow monotonically over time. Adding SLAM or GPS in later sessions provides global updates that bound and shrink this uncertainty.

---

## 5. Essential CLI Reference

```bash
# 1. Verify TF ownership switches
ros2 param get /diff_drive_controller enable_odom_tf   # Expected: False
ros2 param get /ekf_filter_node publish_tf            # Expected: True

# 2. Capture TF tree before/after handover
ros2 run tf2_tools view_frames -o tf_after_fuse

# 3. Verify smooth TF output (no jumping between two broadcasters)
ros2 run tf2_ros tf2_echo odom base_link

# 4. Inspect growing EKF pose covariance
ros2 topic echo /odometry/filtered --once --field pose.covariance
```

---

## 6. Common Traps & Quick Fixes

| Trap | Cause | Fix |
| :--- | :--- | :--- |
| **Robot flickers/jumps in RViz2** | Both `diff_drive_controller` and `ekf_filter_node` publish `odom -> base_link`. | Set `enable_odom_tf: false` in `controllers.yaml` and restart. |
| **`Frame [odom] does not exist`** | `enable_odom_tf` is `false` and EKF has not received sensor messages yet. | Wait ~1–2 seconds after launch or verify `/imu` and `/diff_drive_controller/odom` are active. |
| **YAML edits ignored** | `controllers.yaml` is only read at node startup. | Stop and relaunch `bringup.launch.py`. |
| **Forgetting to reset test error** | Leaving `wheel_separation_multiplier: 1.2` after Step 8. | Always restore `wheel_separation_multiplier: 1.0` and restart. |

---

## 7. Self-Test Review

1. **Which two switches change when the EKF takes over TF, and why both?**
   `publish_tf: true` in `ekf.yaml` and `enable_odom_tf: false` in `controllers.yaml`, enforcing the one-publisher-per-link rule so the transform neither duplicates nor disappears.
2. **Why does `diff_drive_controller` still publish `/diff_drive_controller/odom`?**
   `ekf_filter_node` subscribes to it as `odom0` for linear (`vx`) and angular (`vyaw`) velocity inputs.
3. **Why did raw odometry drift by `-33.90°` in Step 8 while the EKF stayed within `0.03°` of truth?**
   `wheel_separation_multiplier: 1.2` corrupted the wheel kinematic turn calculation, whereas the IMU gyroscope measured true angular velocity directly without using wheel geometry.
4. **Why does position covariance grow continuously while driving?**
   Integrating velocity-only inputs accumulates uncertainty at every predict step without any external position anchor (like SLAM or GPS) to shrink it.
