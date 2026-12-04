
# What SLAM adds later: the `map -> odom` link

Goal of this session: understand what SLAM will add on top of your EKF, check that your robot is ready for it, and learn how the RViz2 visuals behave with all the changes we made.
This is a preview. We install no new package here. The next chat builds the real SLAM.

---

## 1. Simple explanation

Your EKF slows the drift. It cannot stop it, because nothing in the system looks at the world. The EKF only knows "I moved this much since the start".

SLAM adds the missing piece: it looks at the world. SLAM means Simultaneous Localization and Mapping. It does two jobs at the same time:

- It builds a **map** from the lidar scans.
- It finds where the robot is **inside that map**, by matching each new scan to the map.

When the robot sees the same wall again, SLAM knows where it really is, and it can say "the EKF has drifted by this much".

Where does SLAM put this correction? Not in `odom -> base_link`. Reason: `base_link` already has one parent, `odom`, and the EKF owns that link. Also, the EKF link must stay smooth for control code. So SLAM puts the correction in the link above: **`map -> odom`**.

The full chain is then:

```text
map  ->  odom  ->  base_link
 ^         ^           ^
SLAM      EKF      (robot body)
```

A small example with numbers (same heading to keep it simple):

| Who says what                   | x    | y    |
| ------------------------------- | ---- | ---- |
| EKF: robot in `odom`            | 5.00 | 0.00 |
| SLAM: robot in `map`            | 5.10 | 0.30 |
| So SLAM publishes `map -> odom` | 0.10 | 0.30 |

After more driving the EKF drifts more. Then SLAM changes `map -> odom` to a new value. The robot in `odom` stays smooth. Only the link above it moves. This is the exact reason for the REP-105 design from session 3.

---

## 2. Three layers compared

| Question                    | Wheels only                        | Wheels + IMU (EKF)          | EKF + SLAM                     |
| --------------------------- | ---------------------------------- | --------------------------- | ------------------------------ |
| Who publishes the link      | Controller (`odom -> base_link`)   | EKF (`odom -> base_link`)   | SLAM (`map -> odom`) on top    |
| Smooth?                     | Yes                                | Yes                         | `odom` yes, `map` may jump     |
| Drift                       | Grows with distance                | Grows more slowly           | Corrected by the map           |
| Uses the world?             | No                                 | No                          | Yes (lidar)                    |
| Uncertainty of position     | Grows                              | Grows                       | Stays bounded                  |
| Fixed Frame to use in RViz2 | `odom`                             | `odom`                      | `map`                          |

---

## 3. Are we ready for SLAM?

SLAM needs a few things. This table shows what you already have.

| SLAM needs                             | Do you have it?       | Where it comes from                         |
| -------------------------------------- | --------------------- | ------------------------------------------- |
| Lidar scan                             | Yes, but switched off | Bridge entry `scan` (removed to save CPU)   |
| Smooth `odom -> base_link`             | Yes                   | EKF (session 6)                             |
| Fixed link `base_link -> lidar_link`   | Yes                   | URDF (`lidar_joint`)                        |
| Frame names that follow REP-105        | Yes                   | `odom`, `base_link`                         |
| Sim time everywhere                    | Yes                   | `use_sim_time` in launch and YAML           |
| A SLAM package                         | Not yet               | Next chat                                   |

Why the smooth odometry matters: SLAM uses the odometry as a first guess for the next scan match. A better first guess gives a faster and safer match. A jumpy odometry confuses it.

One rule for the next chat: SLAM must publish only `map -> odom`. If a SLAM package has an option to also publish `odom -> base_link`, keep it off. The EKF owns that link (one publisher per link).

---

## 4. How the RViz2 visuals behave with our changes

You saw purple and yellow shapes in RViz2. They come from the **Covariance** part of the **Odometry** display. They show how unsure the message is. Purple is the position. Yellow is the yaw. Arrows are separate, and `Alpha 0` hides them.

The size of a shape is the square root of the covariance number, as far as I know.

What you see in each stage of our work:

| Stage                             | Covariance source                  | What the shapes do                             |
| --------------------------------- | ---------------------------------- | ---------------------------------------------- |
| Session 1 and 2 (raw odom, zeros) | Controller, all zero               | Probably nothing visible (size zero). Not sure |
| Session 5 (raw odom, values set)  | Controller, `0.001` and `0.01`     | Small, fixed shapes (about 3 cm and 6 deg)     |
| Session 6 (filtered odom)         | Computed by the EKF                | Starts small, **grows** while you drive        |
| Later, with SLAM                  | SLAM and EKF together              | Stays bounded when SLAM sees known places      |

Two ideas to remember:

1. The raw shape never changes. The controller copies a number you typed. It does not measure anything.
2. The filtered shape grows. The EKF adds uncertainty at each step, and nothing in the system sees the real position. SLAM is what stops the growth.

How the other visuals behave:

| Visual                     | With `odom` as Fixed Frame   | With `map` as Fixed Frame (after SLAM)                |
| -------------------------- | ---------------------------- | ----------------------------------------------------- |
| Robot model                | Moves smoothly               | Moves smoothly, may shift a little when SLAM corrects |
| `odom` axes (TF display)   | Fixed at the start point     | Moves a little when `map -> odom` changes             |
| Odometry arrows (Keep 100) | A smooth trail that drifts   | The trail is slightly off from the true path          |
| Covariance shape           | Drawn in the odometry frame  | Shifts with the `odom` frame                          |
| Frame `map`                | Does not exist yet           | Appears when SLAM publishes `map -> odom`             |

The picture to hold in mind: the robot glides smoothly over a rubber sheet (`odom`). SLAM does not move the robot. It slides the sheet under it, a little at a time, so that the robot sits on the right spot in the map.

---

## 5. Practical (real commands)

No new package. Launch file for this session: same as session 6.

| Component                                                 | Status                                                |
| --------------------------------------------------------- | ----------------------------------------------------- |
| Everything kept in session 6 (with `ekf_node`)            | Keep                                                  |
| Bridge `scan`                                             | Optional, for step 3 only                             |
| Bridge `camera/image_raw`; camera spawners; `rqt_gui`     | Drop                                                  |
| New                                                       | None in the launch file. Step 4 runs one tool by hand |

**Step 1. Check the tree is ready.** The `-o` option names the output.

```bash
ros2 run tf2_tools view_frames -o ready_for_slam
```

The tree should have `odom` as root, then `base_link`, then the sensor and wheel links. No `map` yet.

**Step 2. Check the lidar link.**

```bash
ros2 run tf2_ros tf2_echo base_link lidar_link
```

You should see a fixed translation of about x = -0.05 and z = 0.08. This comes from your `lidar_joint`. If this link is wrong, SLAM would draw the map shifted.

**Step 3 (optional). Check the scan for five seconds.** Add the `scan` entry back to `bridge.yaml` and restart.

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once --field header.frame_id
```

I expect `lidar_link` and a rate near 5 Hz on your slow PC (10 Hz in sim time). Then **remove the entry again** to save CPU. We switch it on in the next chat.

**Step 4. Fake a SLAM link by hand.** This shows the idea. We publish a fixed `map -> odom`. A real SLAM would update it all the time. As far as I know, `static_transform_publisher` in ROS 2 takes named options. Check yours first:

```bash
ros2 run tf2_ros static_transform_publisher --help
```

Then run it:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.1 --y 0.3 --frame-id map --child-frame-id odom
```

Now in RViz2 set **Fixed Frame** to `map`. The frame exists. The robot appears shifted by (0.1, 0.3) from the `map` origin. The grid, the robot and `odom` all moved together. Drive with teleop. The robot still moves smoothly. Stop the tool with `Ctrl+C`, and set Fixed Frame back to `odom`.

To see a "correction", stop it and start it again with `--x 0.5`. The `odom` axes jump by 0.4 m, while the robot's motion inside `odom` is unchanged.

**Step 5. Watch the covariance shapes behave.** In RViz2, keep the second Odometry display on `/odometry/filtered`. Drive a long loop. The purple shape should grow. Then turn the **Covariance** `Scale` up and down to see its effect. Write down the x variance now and after the loop:

```bash
ros2 topic echo /odometry/filtered --once --field pose.covariance
```

---

## 6. Common traps

| Trap                                              | Why it happens                                  | What to do                                    |
| ------------------------------------------------- | ----------------------------------------------- | --------------------------------------------- |
| RViz2 error: frame `map` does not exist           | Nobody publishes `map -> odom`                  | Use `odom` until SLAM or the fake link runs   |
| Two nodes publish `map -> odom`                   | The fake tool is still running when SLAM starts | Stop the tool with `Ctrl+C`                   |
| SLAM also publishes `odom -> base_link`           | A package option is on                          | Turn it off. The EKF owns that link           |
| Treating `map -> odom` as a constant              | It is only constant in our fake test            | A real SLAM changes it over time              |
| Reading the raw covariance shape as a measurement | It is a number from `controllers.yaml`          | Only the EKF and SLAM shapes are computed     |
| Wrong `base_link -> lidar_link` transform         | URDF position of the lidar is wrong             | Check with `tf2_echo`, fix the URDF           |
| Leaving `scan` in the bridge all the time         | It costs CPU on a slow PC                       | Switch it on only when needed                 |
| Using `map` as Fixed Frame for control code       | `map` can jump                                  | Control code should use `odom`                |

---
