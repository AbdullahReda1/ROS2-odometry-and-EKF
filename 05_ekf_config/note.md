# What an EKF Does, `robot_localization` Config & RViz2 Covariance Analysis

**Course:** ROS 2 Odometry and EKF (Pass 1)
**Package:** `robot_localization` (`ekf_node`)
**Environment:** ROS 2 Jazzy + Gazebo Harmonic (`use_sim_time: true`)

---

## 1. Core Concept: How an EKF Works

An **Extended Kalman Filter (EKF)** estimates the robot's best pose and velocity by combining a mathematical **motion model** with incoming **sensor measurements**, while tracking the **uncertainty (covariance)** of its estimate.

### Two-Step Filter Loop

| Step              | Action                                                                 | Effect on Uncertainty (Covariance)                        |
| :---------------- | :--------------------------------------------------------------------- | :-------------------------------------------------------- |
| **Predict**       | Propagates the robot's state forward using its kinematic motion model. | **Grows** (integration over time adds uncertainty).       |
| **Update**        | Incorporates a new sensor reading and blends it with the prediction.   | **Shrinks** (new measurement reduces uncertainty).        |

### Kalman Gain ($K$) — Trust Weighting

The EKF weights the prediction against each sensor measurement using the **Kalman Gain** ($K \in [0, 1]$):

$$
K = \frac{\hat{P}}{\hat{P} + R}, \qquad \mathbf{x}_{\text{final}} = \hat{\mathbf{x}} + K(\mathbf{z} - \hat{\mathbf{x}})
$$

* **Low sensor noise ($R$ small $\rightarrow K \approx 1$):** The EKF trusts the sensor strongly and pulls the estimate toward the measurement.
* **High sensor noise ($R$ large $\rightarrow K \approx 0$):** The EKF trusts its prediction more and barely moves toward the noisy reading.

### Why "Extended" (Local Linearization via Jacobians)

A standard Kalman Filter only handles **linear** equations ($x_{\text{new}} = x + v\Delta t$). Because turning introduces nonlinear $\cos(\theta)$ and $\sin(\theta)$ terms, the EKF linearizes the motion model locally at each time step using a **Jacobian matrix ($F$)** of partial derivatives:

$$
F = \begin{bmatrix} 1 & 0 & -d \cdot \sin(\theta) \\ 0 & 1 & d \cdot \cos(\theta) \\ 0 & 0 & 1 \end{bmatrix}
$$

### Why EKF Slows Drift (Instead of Eliminating It)

* **Strength:** Fusing wheel forward velocity ($v_x$) with the IMU gyroscope's slip-free yaw rate ($v_{\text{yaw}}$) prevents turning errors from bending the trajectory.
* **Limitation:** Because neither wheels nor the IMU observe external landmarks, small bias and velocity errors still accumulate slowly. Eliminating drift permanently requires **SLAM** (`map -> odom`) in a later module.

---

## 2. Inputs, Outputs & The 15-Element State Vector

`ekf_node` is hardware-agnostic and consumes standard ROS 2 messages (`nav_msgs/msg/Odometry` and `sensor_msgs/msg/Imu`).

### State Vector Order (15 Boolean Flags)

| Index        | 1   | 2     | 3     | 4        | 5         | 6       | 7      | 8      | 9      | 10        | 11         | 12       | 13     | 14     | 15     |
| :----------- | :-- | :---- | :---- | :------- | :-------- | :------ | :----- | :----- | :----- | :-------- | :--------- | :------- | :----- | :----- | :----- |
| **Variable** | `x` | `y`   | `z`   | `roll`   | `pitch`   | `yaw`   |   `vx` |   `vy` |   `vz` | `vroll`   | `vpitch`   |   `vyaw` |   `ax` | `ay`   | `az`   |

### Sensor Fusion Selection (Pass 1)

| Input Topic                            | Fused Variables (`true`) | Ignored Variables (`false`)           | Engineering Rationale                                                                                 |
| :------------------------------------- | :----------------------- | :------------------------------------ | :---------------------------------------------------------------------------------------------------- |
| `odom0`: `/diff_drive_controller/odom` | `vx`, `vyaw`             | `x`, `y`, `yaw`                       | Avoids double-counting integrated wheel positions; lets the EKF integrate velocities directly.        |
| `imu0`: `/imu`                         | `vyaw`                   | `orientation`, `ax`, `ay`, `az`       | Uses clean, slip-free gyroscope turn rate while avoiding noisy double-integrated accelerometer drift. |

---

## 3. Verified `ekf.yaml` Configuration

In Session 5, `ekf_node` runs manually alongside the simulation with `publish_tf: false` so `diff_drive_controller` remains the sole broadcaster of `odom -> base_link`.

```yaml
ekf_filter_node:
  ros__parameters:
    use_sim_time: true

    frequency: 30.0
    sensor_timeout: 0.1
    two_d_mode: true           # Locks z, roll, and pitch to 0 for planar ground motion
    publish_tf: false          # Kept false in Session 5 to prevent duplicate TF publishers

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    odom0: /diff_drive_controller/odom
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, true,
                   false, false, false]
    odom0_queue_size: 10

    imu0: /imu
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,
                  false, false, false]
    imu0_queue_size: 10
```

### Covariance Setup in `controllers.yaml`

Raw wheel odometry defaults to zero covariance (`0.0`), which falsely signals zero uncertainty. Honest non-zero diagonal variances were configured in `controllers.yaml`:

```yaml
    pose_covariance_diagonal:  [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
    twist_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
```

---

## 4. RViz2 Visual Analysis: Raw Odometry vs. EKF Filtered Odometry

Comparing your two RViz2 captures highlights how the EKF dynamically propagates and grows uncertainty compared to static controller covariance:

### Image 1 — Raw Wheel Odometry (`/diff_drive_controller/odom`)

* **Topic & View:** Subscribed to `/diff_drive_controller/odom` with `Covariance` (`Position` and `Orientation`) enabled, zoomed in at `Distance: 3.04 m` (`ROS Time: 1345.99 s`).
* **Visual Behavior:**
  * Displays the 3D robot model with TF axes (`base_link`, wheels, `imu_link`) and a trail of yellow orientation arrows (`Keep: 100`).
  * **Static Position Covariance:** Only a tiny, fixed purple/magenta square (`Color: 204; 51; 204`, `Scale: 1`) appears right under the robot's origin. Because `diff_drive_controller` publishes constant diagonal values (`0.001` for `x, y`), its reported uncertainty never grows regardless of distance traveled.

### Image 2 — EKF Filtered Output (`/odometry/filtered`)

* **Topic & View:** Switched the Odometry display topic to `/odometry/filtered` (`ROS Time: 1360.80 s`), requiring zooming out to `Distance: 25.24 m` to fit the visualization.
* **Visual Behavior:**
  * **Growing Position Covariance Ellipse:** A massive translucent purple/magenta ellipse fills the grid around the robot.
  * **Why It Exploded in Size:** In `ekf.yaml`, we fused only **velocities** (`vx` and `vyaw`) and set all position flags (`x, y, yaw`) to `false`. Because no absolute position sensor (such as GPS or SLAM) is correcting `(x, y)`, the EKF's **Predict** step integrates velocity uncertainty ($P = FPF^T + Q$) continuously over time (`~1360 s` of sim runtime), causing the $(x, y)$ position covariance to grow unboundedly—visually demonstrating why odometry + IMU fusion alone still drifts in position!

---

## 5. Lab Verification Summary & CLI Reference

| Check                     | Command                                                                                               | Verified Result                                                                     |
| :------------------------ | :---------------------------------------------------------------------------------------------------- | :---------------------------------------------------------------------------------- |
| **Launch EKF Manually**   | `ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file ekf.yaml`   | Node `/ekf_filter_node` active and reading `ekf.yaml`.                              |
| **Output Topic & Rate**   | `ros2 topic hz /odometry/filtered`                                                                    | `~23.1 Hz` wall-clock (`30.0 Hz` sim-time target).                                  |
| **Raw vs. Filtered Pose** | `ros2 topic echo /odometry/filtered --once --field pose.pose.position`                                | `x: 0.7529 m` vs. raw `/odom` `x: 0.7492 m`.                                        |
| **TF Ownership Check**    | `ros2 param get /ekf_filter_node publish_tf`                                                          | `False` (`diff_drive_controller` remains sole `odom -> base_link` publisher).       |

---
