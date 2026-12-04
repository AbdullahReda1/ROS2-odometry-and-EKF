# Session 7 Notes: What SLAM Adds Later (`map -> odom`)

## 1. Core Concept: Why SLAM Is Needed on Top of the EKF

* **What the EKF solves:** Blends wheel velocities (`vx`, `vyaw`) and IMU yaw rate (`vyaw`) to slow down drift and keep `odom -> base_link` smooth.
* **What the EKF cannot solve:** Because neither wheel encoders nor an IMU observe external landmarks, small velocity and bias errors accumulate indefinitely over distance.
* **What SLAM adds:** **Simultaneous Localization and Mapping (SLAM)** uses LiDAR scans (`/scan`) to build a map of walls/obstacles and match incoming scans against that map to eliminate accumulated drift.

### REP-105 Transform Chain (`map -> odom -> base_link`)

```text
map  --->  odom  --->  base_link
 ^          ^             ^
SLAM       EKF       (robot body)
```

* **Single-Publisher Rule:** `ekf_filter_node` already owns `odom -> base_link`. SLAM must publish **only `map -> odom`** (never `odom -> base_link`).
* **Where Corrections Go:** When SLAM detects drift, it shifts the `map -> odom` transform. Local control code operating in `odom` stays smooth and jerk-free, while global navigation in `map` snaps to true world coordinates.

#### Numerical Example (Same Heading)

| Source / Frame Relation             |     `x` (m)      |     `y` (m)      | Role                                     |
| :---------------------------------- | :--------------: | :--------------: | :--------------------------------------- |
| **EKF (`odom -> base_link`)**       |      `5.00`      |      `0.00`      | Smooth local estimate (drifted slightly) |
| **SLAM (`map -> base_link`)**       |      `5.10`      |      `0.30`      | True position matched against the map    |
| **SLAM Correction (`map -> odom`)** | **`0.10`**       | **`0.30`**       | Absorbs the drift above `odom`           |

---

## 2. Three Localization Layers Compared

| Feature                    | Wheels Only (Sessions 1–2)         | Wheels + IMU EKF (Sessions 5–6)  | EKF + SLAM (Next Course)                          |
| :------------------------- | :--------------------------------- | :------------------------------- | :------------------------------------------------ |
| **Active Transform(s)**    | `odom -> base_link` (Controller)   | `odom -> base_link` (EKF)        | `map -> odom` (SLAM) + `odom -> base_link` (EKF)  |
| **Trajectory Smoothness**  | Smooth                             | Smooth                           | `odom` smooth; `map` may jump on loop closure     |
| **Long-Term Drift**        | Grows quickly with distance        | Grows more slowly                | Corrected continuously by map matching            |
| **External World Sensing** | None                               | None                             | Yes (2D LiDAR `/scan`)                            |
| **Position Covariance**    | Fixed user-typed constant          | Grows unbounded while driving    | Stays bounded when viewing known features         |
| **RViz2 `Fixed Frame`**    | `odom`                             | `odom`                           | `map`                                             |

---

## 3. RViz2 Visual Behavior Across Course Stages

RViz2's **Odometry** display draws covariance ellipses scaled to the square root ($\sqrt{\text{variance}}$) of `pose.covariance` (purple for position, yellow for yaw):

| Stage                                  | Covariance Source                                | Visual Behavior in RViz2                                                     |
| :------------------------------------- | :----------------------------------------------- | :--------------------------------------------------------------------------- |
| **Sessions 1–2 (Zeroed YAML)**         | `diff_drive_controller` (`0.0`)                  | Invisible (zero radius)                                                      |
| **Session 5 (Honest YAML)**            | `diff_drive_controller` (`0.001` / `0.01`)       | Tiny, static purple shape (~3 cm) that never changes                         |
| **Sessions 6–7 (Filtered EKF)**        | `ekf_filter_node` (computed)                     | Starts small and **expands continuously** during velocity-only driving       |
| **Future SLAM**                        | SLAM + EKF                                       | **Stays bounded** whenever LiDAR scans match the map                         |

* **The Rubber-Sheet Analogy:** Imagine the robot gliding smoothly across a rubber sheet (`odom`). SLAM does not jerk the robot itself; it slides the rubber sheet (`map -> odom`) underneath so the robot sits on the right spot in the map.

---

## 4. Verified Lab Findings (Session 7 Preview)

### A. TF Tree & LiDAR Mounting (`ready_for_slam.pdf`)

* **Root & Dynamic Link:** `odom` is the single tree root; `odom -> base_link` runs at **`30.284 Hz`** (published by `ekf_filter_node`).
* **Wheel Joints:** `left_wheel_link` and `right_wheel_link` update at **`19.483 Hz`**.
* **LiDAR Static Transform (`base_link -> lidar_link`):**
  * **Translation:** `x = -0.050 m`, `y = 0.000 m`, `z = 0.080 m`
  * **Rotation:** `[0.000, 0.000, 0.000]` rad (aligned forward with `base_link`)

### B. Temporary `/scan` Bridge Check

* **Topic & Frame:** `/scan` (`sensor_msgs/msg/LaserScan`) stamps `header.frame_id: lidar_link`.
* **Rate:** **`~7.09 Hz – 7.52 Hz`** wall-clock (~10 Hz sim time on half-speed Gazebo).
* **CPU Rule:** Removed from `bridge.yaml` after verification to save CPU until the SLAM course begins.

### C. Simulated `map -> odom` Correction (`static_transform_publisher`)

1. Started `map -> odom` at `--x 0.1 --y 0.3` and set RViz2 **Fixed Frame** to `map`: the `odom` axes, grid, and robot shifted by `(0.1, 0.3)` while teleop driving remained smooth.
2. Restarted with `--x 0.5 --y 0.3`: the `odom` origin jumped by **`+0.4 m`** (`0.5 - 0.1 = 0.4 m`) in `map`, demonstrating how SLAM shifts `map -> odom` without disturbing `odom -> base_link`.

### D. EKF Position Covariance Growth Over a Loop Drive

| Snapshot        | `xx` Variance (`pose.covariance[0]`)  | `yy` Variance (`pose.covariance[7]`)  | `yaw` Variance (`pose.covariance[35]`)  |
| :-------------- | :-----------------------------------: | :-----------------------------------: | :-------------------------------------: |
| **Before Loop** |                `57.04`                |              `5.516e+11`              |                 `61.19`                 |
| **After Loop**  |              `2.583e+07`              |              `6.291e+11`              |                 `63.22`                 |

---

## 5. CLI Command Reference

```bash
# 1. Verify TF tree hierarchy before SLAM
ros2 run tf2_tools view_frames -o ready_for_slam

# 2. Confirm static LiDAR mount offset
ros2 run tf2_ros tf2_echo base_link lidar_link

# 3. Verify bridged laser scan rate and frame_id
ros2 topic hz /scan
ros2 topic echo /scan --once --field header.frame_id

# 4. Simulate a static map -> odom shift in RViz2
ros2 run tf2_ros static_transform_publisher --x 0.1 --y 0.3 --frame-id map --child-frame-id odom

# 5. Inspect growing EKF pose covariance
ros2 topic echo /odometry/filtered --once --field pose.covariance
```

---

## 6. Common Traps & Self-Test Review

### Common Traps to Avoid

* **Setting RViz2 `Fixed Frame` to `map` before SLAM runs:** Causes `frame [map] does not exist` errors until a node publishes `map -> odom`.
* **Leaving `static_transform_publisher` running alongside SLAM:** Creates two publishers on `map -> odom` and makes the robot jump violently.
* **Allowing SLAM to publish `odom -> base_link`:** Conflicts with `ekf_filter_node`; disable any `publish_odom_tf` flag inside the SLAM package.
* **Using `map` for local velocity control:** Always run local controllers in `odom` so SLAM loop closures do not cause sudden motor jerks.
