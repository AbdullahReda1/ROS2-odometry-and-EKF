
# Fuse wheel odometry with the IMU and check the result (Pass 1)

Goal of this session: let the EKF take over `odom -> base_link`, and check that the fused result is sound.
You need this because from now on the robot pose in your system comes from the EKF, not from the raw wheels.

---

## 1. Simple explanation

Until now the controller published `odom -> base_link`. The EKF listened and made a second, better pose on `/odometry/filtered`. Nobody used that pose yet.

Today we hand over the job. The EKF publishes the TF. The controller stops publishing it, but it still publishes the odometry topic, because the EKF needs it as input.

The rule from session 3 decides the plan: **one publisher per link**. So two switches change together. If you change only one, you get either two publishers (jumping robot) or none (missing frame).

| Switch           | File                 | Before | After |
| ---------------- | -------------------- | ------ | ----- |
| `publish_tf`     | `ekf.yaml`           | false  | true  |
| `enable_odom_tf` | `controllers.yaml`   | true   | false |

The data flow after the change:

```text
wheels  --> diff_drive_controller --> /diff_drive_controller/odom --+
                                                                    +--> ekf_filter_node --> /odometry/filtered
IMU     --> bridge --> /imu ----------------------------------------+                   \--> TF: odom -> base_link
```

Why the filtered pose is the one to use: it already mixes both sources, and it comes with an honest uncertainty. Later, SLAM will sit on top of it and add `map -> odom`.

---

## 2. The two edits

In `ekf.yaml`, change one line:

```yaml
    publish_tf: true           # session 6: the EKF now owns odom -> base_link
```

In `controllers.yaml`, change one line:

```yaml
    enable_odom_tf: false      # the EKF publishes odom -> base_link now
```

Why we keep the covariance edit from session 5: it stays. The EKF still needs honest numbers.

Why `world_frame` stays `odom`: with `odom` the EKF publishes `odom -> base_link`. If it were `map`, the EKF would try to publish `map -> odom`, which is the job of SLAM. We do not want that.

The EKF node is now part of the launch file (you added it after session 5). So it starts at the same time as the controllers. This also fixes a start problem: without the controller TF, the `odom` frame does not exist until the EKF has data. In RViz2 you may see the frame appear a few seconds late. That is normal.

---

## 3. What to compare

You have three poses of the same robot:

| Source            | What it is                 | How you read it                                 |
| ----------------- | -------------------------- | ----------------------------------------------- |
| Raw odometry      | Wheels only                | `/diff_drive_controller/odom`                   |
| Filtered odometry | Wheels + IMU, from the EKF | `/odometry/filtered`                            |
| Gazebo truth      | The real pose in the sim   | `/world/myWorld/pose/info`, model `myrobot`     |

Your robot is spawned at x = 0, y = 0, facing forward. So the Gazebo world frame and the `odom` frame start the same. That makes a direct comparison fair.

What to expect in the sim: the three will be close. Your wheels slip little and your IMU is perfect. So the EKF has little to fix. Do not be disappointed. The value of the EKF shows when there is an error to fix. Step 8 makes one on purpose.

---

## 4. Reading the uncertainty

The filtered message also holds a covariance. It is not zero like the raw one was. It shows how sure the EKF is.

| Where to look                     | What it tells you                                 |
| --------------------------------- | ------------------------------------------------- |
| `pose.covariance`, first number   | Uncertainty of x. It grows while the robot drives |
| `pose.covariance`, last number    | Uncertainty of yaw                                |
| `twist.covariance`                | Uncertainty of the speeds                         |

Why it grows: the predict step adds uncertainty at every cycle (session 5). A sensor update only slows this down. With no absolute reference, the uncertainty of position never shrinks. This is the number that SLAM will fix later.

---

## 5. Practical (real commands)

Launch file for this session:

| Component                                                           | Status                       |
| ------------------------------------------------------------------- | ---------------------------- |
| Everything kept in session 5                                        | Keep                         |
| `ekf_node` in the launch file                                       | Keep (added after session 5) |
| Bridge `scan`, `camera/image_raw`; camera spawners; `rqt_gui`       | Drop                         |

**Step 1. Record the "before" tree.** First run the launch file with the old settings (`publish_tf: false`, `enable_odom_tf: true`). The `-o` option names the output.

```bash
ros2 run tf2_tools view_frames -o tf_before
```

Open the PDF and look at the shape of the tree. The broadcaster label may only say `default_authority` in ROS 2. Not sure. So use the PDF to compare the shape, not to find who publishes.

**Step 2. Stop the launch, make the two edits** from section 2, and start it again.

**Step 3. Check the two switches.**

```bash
ros2 param get /diff_drive_controller enable_odom_tf
ros2 param get /ekf_filter_node publish_tf
```

You should see `False` and `True`.

**Step 4. Record the "after" tree.**

```bash
ros2 run tf2_tools view_frames -o tf_after
```

The shape of the tree must stay the same. Compare the two PDFs. The proof of who publishes comes from step 5.

**Step 5. Check that the link is smooth.**

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

Drive a little. The numbers must change smoothly. If they flip between two sets of values, two nodes still publish the link. Go back to step 3. Note: `ros2 topic info /tf --verbose` is not proof. It lists all nodes that created a `/tf` publisher, also the ones that send nothing.

**Step 6. Add the filtered pose in RViz2.** Add a second **Odometry** display. Set its topic to `/odometry/filtered` and give it a different colour. Keep **Fixed Frame** on `odom`. Drive a loop with teleop. You now see two arrow trails, one raw and one filtered. Both should look alike in the sim.

**Step 7. Compare the numbers with Gazebo truth.** Drive a loop and stop. Then read all three at the same moment. Run the three commands one after the other.

```bash
ros2 topic echo /diff_drive_controller/odom --once --field pose.pose
ros2 topic echo /odometry/filtered --once --field pose.pose
gz topic -e -t /world/myWorld/pose/info -n 1 | grep -A14 'name: "myrobot"'
```

If `-n 1` is not accepted by your `gz topic`, press `Ctrl+C` after the first message. Not sure about the option on your version.

To turn the quaternion into a yaw angle in degrees (a flat robot, approximate):

```bash
python3 -c "import math; z=0.0; w=1.0; print(math.degrees(2*math.atan2(z, w)))"
```

Put your `z` and `w` in place of `0.0` and `1.0`. Make a small table: x, y, yaw for the three sources. The difference to Gazebo truth is the error of each source.

**Step 8 (optional). Make an error on purpose.** The sim has too little slip to show the EKF at work. So we fake a wheel error. In `controllers.yaml` set:

```yaml
    wheel_separation_multiplier: 1.2
```

Restart. Now the controller thinks the wheels are 20 percent further apart. So its turn rate is wrong, about 17 percent too low. The IMU gyro does not know about this, and it reads the true turn rate. Spin the robot in place for a while. Then compare the yaw of raw odometry, filtered odometry and Gazebo truth.

What to expect: raw yaw is clearly wrong. Filtered yaw is between raw and truth, closer to truth if the filter trusts the IMU more. I am not sure how close, because the sim IMU covariance may be zero. That is a good thing to observe and note down.

When done, set `wheel_separation_multiplier` back to `1.0`. I think it may also work at runtime with `ros2 param set`, but I am not sure it takes effect that way. Use the file and restart.

**Step 9. Check the uncertainty.**

```bash
ros2 topic echo /odometry/filtered --once --field pose.covariance
```

Read it once at the start and once after a long drive. The first number should be larger the second time.

**Step 10 (optional). Record a bag with your own name.**

```bash
ros2 bag record -o fuse_test /imu /diff_drive_controller/odom /odometry/filtered
```

We can replay it later without Gazebo, which saves your slow PC.

---

## 6. Common traps

| Trap                                             | Why it happens                                                 | What to do                                                 |
| ------------------------------------------------ | -------------------------------------------------------------- | ---------------------------------------------------------- |
| Robot jumps or flickers in RViz2                 | Both EKF and controller publish `odom -> base_link`            | Set `enable_odom_tf: false` and restart                    |
| Frame `odom` does not exist                      | Controller TF is off and the EKF is not running or has no data | Check `ros2 node list`, then `/imu` and the odom topic     |
| Changed `controllers.yaml` but nothing changed   | The controller reads it only at start                          | Stop and restart the launch                                |
| EKF set `world_frame: map`                       | Copy mistake                                                   | Keep `odom` until SLAM                                     |
| Filtered pose equals raw pose exactly            | IMU not used, or `imu0_config` has no true value               | Check both config lists                                    |
| Judging the EKF by one short run in the sim      | The sim has little slip and a perfect IMU                      | Make an error on purpose (step 8)                          |
| Comparing at different moments                   | The robot kept moving between commands                         | Stop the robot first                                       |
| Leaving `wheel_separation_multiplier` at 1.2     | You forgot to undo the test                                    | Set it back to `1.0`                                       |

---
