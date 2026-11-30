
# What an EKF does, and the robot_localization config

Goal of this session: understand what an EKF does in simple words, and write the config file `ekf.yaml` that mixes your wheel odometry with your IMU.
We run the EKF but we do not let it publish TF yet. In session 6 we switch it on and check the result.

---

## 1. Simple explanation

An EKF is a filter. It keeps one best guess of where the robot is, and it also keeps how **sure** it is about that guess. EKF means Extended Kalman Filter.

It repeats two steps all the time:

| Step    | What happens                                          | What happens to the uncertainty  |
| ------- | ----------------------------------------------------- | -------------------------------- |
| Predict | Use a motion model to guess where the robot is now    | Grows (a guess is never perfect) |
| Update  | A sensor gives a measurement. Blend it with the guess | Shrinks (new information)        |

How the blend works: the filter trusts each side by its uncertainty. A sensor with small noise pulls the answer strongly. A sensor with big noise pulls it only a little. This is called the **Kalman gain**. Think of two scales. One is very exact, one is rough. You would listen more to the exact one.

Why "Extended": a robot that turns moves along curves. A plain Kalman filter only handles straight-line maths. The extended version bends the maths locally so it can handle turning.

Why this fits your robot: the wheels are good for speed but weak for turning (slip). The IMU gyro is good for turning but useless for position. The EKF takes the good part of each. The wheels give the forward speed. The gyro gives the turn rate. The result drifts less than the wheels alone.

The EKF does not remove drift fully. It only slows it. Fixing drift for good needs SLAM (next chat).

---

## 2. What the EKF reads and writes

`robot_localization` has a node called `ekf_node`.

| Direction | What                                   | Your topic                           |
| --------- | -------------------------------------- | ------------------------------------ |
| Reads     | Wheel odometry (`nav_msgs/Odometry`)   | `/diff_drive_controller/odom`        |
| Reads     | IMU (`sensor_msgs/Imu`)                | `/imu`                               |
| Writes    | Filtered odometry                      | `odometry/filtered` (default name)   |
| Writes    | TF `odom -> base_link` (optional)      | `/tf`                                |

I think the default output name is `odometry/filtered`, with the node at root. Not sure. Check with `ros2 topic list` in step 6.

Why the EKF reads `Odometry` and not raw wheel angles: the controller already turned wheels into a clean message. The EKF is made to take any source in a standard message type. So you can add more sources later without changing the EKF.

---

## 3. The 15 numbers

The EKF state has 15 numbers. For every input you choose which of them to use, with a list of 15 true/false values. The order is always the same:

| Index | 1 | 2 | 3 | 4    | 5     | 6   | 7  | 8  | 9  | 10    | 11     | 12   | 13 | 14 | 15 |
| ----- | - | - | - | ---- | ----- | --- | -- | -- | -- | ----- | ------ | ---- | -- | -- | -- |
| Name  | x | y | z | roll | pitch | yaw | vx | vy | vz | vroll | vpitch | vyaw | ax | ay | az |

The groups are: position (x y z), angle (roll pitch yaw), speed (vx vy vz), turn rate (vroll vpitch vyaw), and acceleration (ax ay az).

Your robot drives on a flat floor, so most of these are not needed. We set `two_d_mode: true`. In this mode the EKF fixes z, roll and pitch to zero.

What we choose for each input in pass 1:

| Input      | Use              | Do not use         | Reason                                                                                     |
| ---------- | ---------------- | ------------------ | ------------------------------------------------------------------------------------------ |
| Wheel odom | `vx`, `vyaw`     | x, y, yaw          | The wheels measure speed. Their position already drifted. The EKF adds up the speed itself |
| IMU        | `vyaw`           | orientation, accel | The gyro rate is the clean part. Accel is noisy and double-counts                          |

Why speed and not position: as far as I know it is the usual advice for wheel odometry. The position in `/odom` is already an addition of the speed. If you give the EKF both, it counts the same motion twice. Not sure about all cases. Pass 2 will test it.

---

## 4. The config file

Save this as `ekf.yaml`. Every name below is a real `robot_localization` parameter, as far as I know. To check a name on your machine, use `ros2 param list /ekf_filter_node` when the node runs.

```yaml
ekf_filter_node:
  ros__parameters:
    use_sim_time: true

    frequency: 30.0
    sensor_timeout: 0.1
    two_d_mode: true
    publish_tf: false          # session 5: do not publish TF yet

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    odom0: /diff_drive_controller/odom
    odom0_config: [false, false, false,    # x,  y,  z
                   false, false, false,    # roll, pitch, yaw
                   true,  false, false,    # vx, vy, vz
                   false, false, true,     # vroll, vpitch, vyaw
                   false, false, false]    # ax, ay, az
    odom0_queue_size: 10

    imu0: /imu
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,      # only vyaw
                  false, false, false]
    imu0_queue_size: 10
```

Why each group is there:

| Parameter                                        | What it does                                    | Why we set it this way                                                   |
| ------------------------------------------------ | ----------------------------------------------- | ------------------------------------------------------------------------ |
| `use_sim_time`                                   | Use the Gazebo clock                            | The node runs by hand, not from the launch file                          |
| `frequency`                                      | How often the filter runs (Hz)                  | 30 is a safe start. It is in sim time, so about 15 Hz on your wall clock |
| `sensor_timeout`                                 | How long to wait before a sensor counts as lost | Short, so a dead sensor is noticed                                       |
| `two_d_mode`                                     | Keep the robot on a plane                       | Flat floor, fewer things to go wrong                                     |
| `publish_tf`                                     | Whether the EKF publishes `odom -> base_link`   | False now, because the controller still does it                          |
| `map_frame`, `odom_frame`, `base_link_frame`     | Frame names                                     | Must match your TF tree                                                  |
| `world_frame`                                    | The frame the EKF output is in                  | `odom`, because there is no `map` yet                                    |
| `odom0`, `imu0`                                  | Input topics                                    | Numbers `0`, `1`, `2`... name each input                                 |
| `odom0_config`, `imu0_config`                    | The 15 true/false values per input              | See section 3                                                            |
| `odom0_queue_size`, `imu0_queue_size`            | How many messages to keep                       | 10 is a normal start                                                     |

Why `world_frame` is `odom`: the EKF outputs the robot pose in one world frame. With only wheels and IMU, the best we have is the smooth `odom` frame. When SLAM comes, a second filter or SLAM itself will handle `map`.

The top key `ekf_filter_node` is the **node name**. The YAML only works if the running node has exactly this name. See the trap in section 7.

---

## 5. Give the EKF honest covariance

Remember session 1: your odometry covariance was all zeros. Zero means "I am perfectly sure". That is false, and the EKF uses these numbers to decide how much to trust each input. How `robot_localization` treats a zero, I am not sure. Do not risk it.

The parameter description on your machine suggested a start value: `[0.001, 0.001, 0.001, 0.001, 0.001, 0.01]`. Put it in your `controllers.yaml`:

```yaml
    pose_covariance_diagonal:  [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
    twist_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
```

The six numbers are in the order x, y, z, roll, pitch, yaw. The EKF reads `vx` and `vyaw` from the twist one, which are the first and the last number.

The IMU may also have zero covariance in the sim, because the sim IMU has no noise. Check it in step 4. If it is zero, the filter may trust the gyro too much. We look at this in session 6 if the result looks wrong.

---

## 6. Practical (real commands)

Launch file for this session: same as session 4. The EKF is **not** in the launch file yet. We run it by hand first. Reason: it is easy to edit the YAML and restart only the EKF, and the sim keeps running on your slow PC.

| Component                                                           | Status                     |
| ------------------------------------------------------------------- | -------------------------- |
| Everything kept in session 4 (with `imu` bridge and `rviz2`)        | Keep                       |
| `ekf_node`                                                          | **New**, run by hand       |
| Bridge `scan`, `camera/image_raw`; camera spawners; `rqt_gui`       | Drop                       |

**Step 1. Check the package.** You installed it at the end of session 4.

```bash
ros2 pkg prefix robot_localization
ros2 pkg executables robot_localization
```

You should see `ekf_node` in the list.

**Step 2. Edit `controllers.yaml`** with the covariance lines from section 5. Save `ekf.yaml` in the same folder.

**Step 3. Start the simulation** with your launch file, as in session 4.

**Step 4. Check the IMU covariance.**

```bash
ros2 topic echo /imu --once --field angular_velocity_covariance
```

**Step 5. Start the EKF in a second terminal.** The `-r __node:=` part sets the node name to match the YAML.

```bash
ros2 run robot_localization ekf_node --ros-args \
  -r __node:=ekf_filter_node \
  --params-file ekf.yaml
```

**Step 6. Check that it runs.**

```bash
ros2 node list
ros2 topic list -t | grep filtered
ros2 param get /ekf_filter_node two_d_mode
ros2 topic hz /odometry/filtered
```

The last command shows the filter rate. It will look lower than 30 because Gazebo runs at about half real time.

**Step 7. Compare raw and filtered.** Drive a little with teleop, then read both:

```bash
ros2 topic echo /diff_drive_controller/odom --once --field pose.pose.position
ros2 topic echo /odometry/filtered --once --field pose.pose.position
```

The numbers should be close but not the same. In the sim the wheels slip little and the IMU is perfect, so the difference is small. We look at this in more detail in session 6.

**Step 8. Check that the EKF does not publish TF.**

```bash
ros2 param get /ekf_filter_node publish_tf
ros2 topic info /tf --verbose
```

The first command should say False. The second will list ekf_filter_node as a publisher anyway. This is not proof that it sends. As far as I know, a node creates its /tf publisher at start, even when it sends nothing. The same is true for the controller when enable_odom_tf is false.

The decisive test (optional): set enable_odom_tf: false in controllers.yaml, keep publish_tf: false, and restart. Now nobody should publish odom -> base_link, so ros2 run tf2_ros tf2_echo odom base_link must fail with a missing frame. If the frame still exists, the EKF is sending. Set enable_odom_tf back to true after the test.

---

## 7. Common traps

| Trap                                         | Why it happens                                                 | What to do                              |
| -------------------------------------------- | -------------------------------------------------------------- | --------------------------------------- |
| All YAML values ignored, filter does nothing | Node name does not match the top key                           | Use `-r __node:=ekf_filter_node`        |
| No output topic                              | Inputs are missing or not bridged                              | Check `/imu` and the odom topic exist   |
| No output, node warns about time             | `use_sim_time` is missing                                      | Put `use_sim_time: true` in the YAML    |
| Two nodes publish `odom -> base_link`        | EKF `publish_tf` is true while the controller also publishes   | Keep it false until session 6           |
| Using x, y, yaw from wheels and speed too    | The same motion is counted twice                               | Choose one: speed (our choice)          |
| Zero covariance on the input                 | The sim has no noise                                           | Set honest values (section 5)           |
| Config list has 14 or 16 values              | A value was lost when you edited                               | Count: always 15 per input              |
| Wrong frame names                            | Names differ from the TF tree                                  | Use `odom` and `base_link`              |
| Judging the filter rate with a wall clock    | Gazebo runs at half real time                                  | Think in sim time                       |

---
