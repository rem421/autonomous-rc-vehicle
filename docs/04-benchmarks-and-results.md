[← Chapter 3: Perception & Navigation Algorithms](./03-perception-and-navigation-algorithms.md) | [README](../README.md)

# Chapter 4 — 7-Track Gazebo Benchmark, Results, Limitations & Future Work

To evaluate **P1 (Nav2 A\*)**, **P2 (Custom $C^2$ B-Spline + Adaptive Pure Pursuit)**, and **P3 (Custom 3D Hybrid A\* with Reversing)** under identical, repeatable conditions, all three stacks were benchmarked across **7 custom Gazebo Harmonic tracks** (`21` autonomous runs total) with live EKF + `slam_toolbox` localization (`3 cm/px`, `0.38 m` inflation, $a_{y,\max} = 0.46\text{ m/s}^2$, `ROS_DOMAIN_ID=42`) and zero operator intervention.

---

## 1. Benchmark Suite & Telemetry Pipeline

Every run in [`suite_final_7tracks_ay046`](../benchmarks/suite_final_7tracks_ay046/results_manifest.csv) started from identical coordinates `(0, 0)` and traversed the same ordered waypoint sequence (`WP1, WP2, ...`) in its corresponding world under [`sim/worlds/`](../sim/worlds/).

A native C++17 logger ([`nav_benchmark_logger.cpp`](../src/ros2_ws/src/rc_autonomy/src/nav_benchmark_logger.cpp)) recorded a **15-column CSV** at **20 Hz** (buffered every 20 samples for negligible CPU impact): `timestamp_s`, `variant`, `x`, `y`, `yaw`, `cte_m`, `curvature`, `cmd_v`, `cmd_delta`, `loop_ms`, `plan_ms`, `min_lidar_m`, `estop`, `cpu_pct`, and `temp_c`.

| Track | World File & Layout | Footprint / WPs | Isolated Engineering Test |
| :---: | :--- | :---: | :--- |
| **T1** | [`track1_speed.sdf`](../sim/worlds/track1_speed.sdf) — Long straight & $180^\circ$ sweep | $10.0 \times 4.4\text{ m}$ / 4 WP | Top-speed (`0.65 m/s`) stability, sweep smoothness, corridor SLAM aliasing resistance |
| **T2** | [`track2_corners90.sdf`](../sim/worlds/track2_corners90.sdf) — Four $90^\circ$ corners | $8.0 \times 5.4\text{ m}$ / 5 WP | Steering saturation, exit overshoot, and corner clearance around a central island |
| **T3** | [`track3_chicane.sdf`](../sim/worlds/track3_chicane.sdf) — Tight S-chicane | $9.6 \times 3.4\text{ m}$ / 4 WP | Rapid alternating curvature reversals between three baffles |
| **T4** | [`track4_obstacles.sdf`](../sim/worlds/track4_obstacles.sdf) — Pillars & `1.16 m` gate | $9.2 \times 4.6\text{ m}$ / 4 WP | Point-obstacle avoidance, gate centering, and tracking accuracy |
| **T5** | [`track5_trap.sdf`](../sim/worlds/track5_trap.sdf) — Non-holonomic cul-de-sac | $7.2 \times 4.3\text{ m}$ / 3 WP | Start nose-in inside a `1.25 m` pocket (wall `1.35 m` ahead), goal behind `1.4 m` gate |
| **T6** | [`track6_slalom.sdf`](../sim/worlds/track6_slalom.sdf) — 6-gate deep slalom | $15.2 \times 4.7\text{ m}$ / 3 WP | Six alternating baffles (`1.44 m` gates every `2.0 m`) testing sustained $C^2$ continuity |
| **T7** | [`track7_f1_circuit.sdf`](../sim/worlds/track7_f1_circuit.sdf) — Polygonal F1 circuit | $16.2 \times 9.4\text{ m}$ / 8 WP | `40.5 m` closed loop (`1.85 m` wide, 15 corner posts) testing racing line & long-run SLAM |

---

## 2. Complete Quantitative Results (21 Runs)

![Overall 7-track benchmark summary comparing completion, lap time, tracking accuracy, and steering smoothness across P1, P2, and P3](../assets/msc/bench-summary-metrics.png)

### Master Comparison Table (`suite_final_7tracks_ay046`)

| Track | Variant | Status | Time [s] | Dist [m] | RMS CTE [cm] | Max CTE [cm] | Mean $\|\dot{\delta}\|$ [rad/s] | Jerks (`>120°/s`) | Min LiDAR [cm] | Loop [ms] | Plan [ms] |
| :---: | :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **T1** | P1 Nav2 A\* | OK (4/4) | 26.20 | 15.82 | 6.7 | 38.2 | 0.19 | 6 | 43.5 | 0.17 | 393 |
| | P2 B-Spline | OK (4/4) | **23.70** | **15.05** | 16.8 | 63.4 | 0.07 | **0** | 46.0 | 0.14 | **0.55** |
| | P3 Hybrid A\* | OK (4/4) | 24.08 | 15.25 | **2.8** | **8.9** | **0.06** | **0** | **64.7** | 0.16 | 2.64 |
| **T2** | P1 Nav2 A\* | OK (5/5) | 24.70 | **15.07** | 5.8 | 22.5 | 0.28 | 10 | 39.8 | 0.17 | 278 |
| | P2 B-Spline | OK (5/5) | **23.99** | 15.14 | 11.5 | 38.5 | 0.14 | **0** | 37.8 | 0.17 | **0.48** |
| | P3 Hybrid A\* | OK (5/5) | 24.06 | 15.34 | **3.5** | **10.4** | **0.08** | 1 | **42.2** | 0.14 | 1.55 |
| **T3** | P1 Nav2 A\* | OK (4/4) | 15.77 | 8.90 | **6.8** | 24.5 | 0.27 | 5 | 54.7 | 0.25 | 421 |
| | P2 B-Spline | OK (4/4) | **13.64** | **8.55** | 11.0 | 25.5 | 0.20 | **0** | **58.3** | 0.16 | **0.21** |
| | P3 Hybrid A\* | OK (4/4) | 14.23 | 8.58 | 8.1 | **22.3** | **0.17** | **0** | 42.9 | 0.29 | 1.74 |
| **T4** | P1 Nav2 A\* | OK (4/4) | 14.43 | 7.39 | 3.2 | 13.4 | 0.23 | 6 | **42.2** | 0.23 | 265 |
| | P2 B-Spline | OK (4/4) | **11.16** | 7.36 | **3.0** | **6.4** | **0.09** | **0** | 38.7 | 0.14 | **0.54** |
| | P3 Hybrid A\* | OK (4/4) | 11.62 | **7.35** | 6.2 | 18.2 | 0.16 | **0** | 37.8 | 0.15 | 1.94 |
| **T5** | P1 Nav2 A\* | `TIMEOUT` (0/3) | 50.00 | 1.52 | — | — | — | 2 | 41.5 | 0.30 | 1420 |
| | P2 B-Spline | `ESTOP` (0/3) | 4.00 | 0.71 | — | — | — | 0 | 23.4 | 0.24 | 6.26 |
| | **P3 Hybrid A\*** | **OK (3/3)** | **17.81** | **9.07** | **6.0** | **15.3** | **0.24** | **2** | **28.1** | **0.26** | **4.45** |
| **T6** | P1 Nav2 A\* | OK (3/3) | **26.08** | 16.95 | **2.3** | **7.6** | 0.41 | 10 | **37.7** | 0.23 | 300 |
| | P2 B-Spline | OK (3/3) | **26.08** | 16.64 | 5.2 | 9.8 | 0.17 | **0** | 29.6 | 0.10 | **0.92** |
| | P3 Hybrid A\* | OK (3/3) | 26.47 | **16.55** | 4.6 | 11.1 | **0.16** | **0** | 35.0 | 0.07 | 4.26 |
| **T7** | P1 Nav2 A\* | OK (8/8) | 59.79 | 36.73 | 5.9 | 31.3 | 0.32 | 19 | **35.3** | 0.17 | 355 |
| | P2 B-Spline | OK (8/8) | **56.76** | **35.87** | 9.4 | 35.2 | 0.16 | **0** | 30.1 | 0.07 | **0.71** |
| | P3 Hybrid A\* | OK (8/8) | 58.03 | 37.13 | **4.4** | **10.4** | **0.13** | **0** | 22.6 | 0.07 | 2.87 |
| **Avg\*** | **P1 Nav2 A\*** | 6/7 (85.7%) | 27.83 | 16.81 | 5.1 | 22.9 | 0.28 | 56† | **42.2** | 0.20 | 335.2 |
| *(6 shared)* | **P2 B-Spline** | 6/7 (85.7%) | **25.89** | **16.44** | 9.5 | 29.8 | 0.14 | **0†** | 40.1 | 0.13 | **0.57** |
| | **P3 Hybrid A\*** | **7/7 (100%)** | 26.42 | 16.70 | **4.9** | **13.6** | **0.13** | 1† | 40.9 | 0.15 | 2.50 |

> **Methodological note:** *Avg\** aggregates the six tracks completed by all three stacks (`T1–T4, T6, T7`); † denotes cumulative servo jerks (`>120°/s`, i.e., `>6°` in a 50 ms tick) across those six tracks. `Dist`, `RMS CTE`, `Max CTE`, `Mean |δ̇| [rad/s]`, and `Loop [ms]` are computed directly over all recorded CSV telemetry samples. Active-motion filtering (`|v| > 0.015 m/s`, used in the thesis summary charts below to exclude start/cusp/stop ticks) yields slightly tighter active-motion averages: active steering rate `18.7 °/s` (Nav2) vs. `9.1 °/s` (B-Spline, `-51.3%`) vs. `8.5 °/s` (Hybrid A\*, `-54.5%`), and active RMS CTE `5.6 cm` (Nav2) vs. `10.4 cm` (B-Spline) vs. `5.5 cm` (Hybrid A\*; `3.0 / 3.8 / 4.5 cm` on T1/T2/T7).

### Metric Breakdown Charts

| Completion Time Across 7 Tracks | Mean Steering Rate (Smoothness) |
| :---: | :---: |
| ![Completion time across 7 tracks](../assets/msc/bench-summary-time.png) | ![Mean steering rate across 7 tracks](../assets/msc/bench-summary-steer.png) |

| Minimum 360° LiDAR Clearance | Planning Latency (Logarithmic Scale) |
| :---: | :---: |
| ![Minimum LiDAR clearance across 7 tracks](../assets/msc/bench-summary-clearance.png) | ![Planning latency across 7 tracks (log scale)](../assets/msc/bench-summary-plan.png) |

---

## 3. Track-by-Track Highlights

### Open Speed, $90^\circ$ Corners, Chicanes & Obstacles (`T1–T4`, `T6`)

| Track 1 — Speed & $180^\circ$ Sweep | Track 2 — Four $90^\circ$ Corners |
| :---: | :---: |
| ![Track 1 trajectories](../assets/msc/bench-track1-speed.png) | ![Track 2 trajectories](../assets/msc/bench-track2-corners90.png) |

| Track 3 — Tight S-Chicane | Track 4 — Pillars & `1.16 m` Gate |
| :---: | :---: |
| ![Track 3 trajectories](../assets/msc/bench-track3-chicane.png) | ![Track 4 trajectories](../assets/msc/bench-track4-obstacles.png) |

![Track 6 — 6-Gate Deep Slalom Trajectories](../assets/msc/bench-track6-slalom.png)

- **Track 1 (Speed):** B-Spline (`23.70 s`) and Hybrid A\* (`24.08 s`) beat Nav2 (`26.20 s`) by over 2 seconds. Hybrid A\* holds `2.8 cm` all-sample (`3.0 cm` active) RMS CTE and `64.7 cm` clearance while sweeping the $180^\circ$ turn in one continuous `23.7°` deflection; Nav2 hits $\pm 28.6^\circ$ saturation for `12%` of the run.
- **Track 2 ($90^\circ$ Corners):** Nav2 saturates at `+28.6°` on every corner (`15%` of total time) and counter-steers to `-24°` on exit (`10` jerks). Hybrid A\* never saturates (`23.2°` peak, `3.5 cm` RMS CTE), and B-Spline finishes fastest (`23.99 s`) with zero jerks.
- **Track 3 (S-Chicane) & Track 4 (Obstacles):** B-Spline dominates tight forward-only obstacle avoidance — cutting lap time by **`-13.5%`** on T3 (`13.64 s` vs. `15.77 s`, `58.3 cm` clearance) and **`-22.7%`** on T4 (`11.16 s` vs. `14.43 s`, `3.0 cm` RMS CTE, passing `< 1 cm` from the center of the `1.16 m` gate while maintaining `0.64 m/s` average speed). Nav2 stalls briefly to `0 m/s` before the final pillar on T4.
- **Track 6 (6-Gate Slalom):** Across six alternating baffles, B-Spline and Hybrid A\* trace clean sine waves within `±21.8°` (`0` jerks), whereas Nav2 generates sawtooth spikes to the mechanical stops on every gate (`0.41 rad/s`, `10` jerks).

### Track 5 — Non-Holonomic Cul-de-Sac Trap (`1.25 m` Pocket)

![Track 5 trajectories showing Hybrid A* reverse exit (dashed) vs. B-Spline E-Stop and Nav2 timeout](../assets/msc/bench-track5-trap.png)

| Linear Velocity $v(s)$ (Orange = Reverse) | Minimum 360° LiDAR Clearance $d_{\min}(s)$ |
| :---: | :---: |
| ![Track 5 velocity profile](../assets/msc/bench-track5-vel.png) | ![Track 5 LiDAR clearance profile](../assets/msc/bench-track5-lidar.png) |

Track 5 isolates the hard limit of forward-only planners: the vehicle starts facing a wall `1.35 m` ahead inside a `1.25 m` corridor narrower than its turning diameter.
- **P1 (Nav2 A\*):** Cannot plan a reverse exit and remains trapped until the `50.00 s` `TIMEOUT`.
- **P2 (B-Spline):** Immediately turns to full lock (`+28.6°`) trying to swing around forward. As front clearance crosses the `26 cm` threshold, the independent `LiDAR E-Stop` latches and halts the car without contact at **`23.4 cm`** from the wall (`4.00 s`) — proving the reactive safety layer works when forward planning runs out of room.
- **P3 (Hybrid A\*):** Plans a full 3D reverse-and-exit maneuver in `4.45 ms`, reverses at `-0.35 m/s` for `25.5%` of the run, pauses `0.5 s` at the cusp to swap gear and re-angle the wheels, then accelerates to `0.65 m/s` through the `1.4 m` doorway to complete `3/3` waypoints in **`17.81 s`** (`28.1 cm` minimum clearance).

### Track 7 — `40.5 m` Polygonal F1 Circuit (15 Corners, 8 Waypoints)

![Track 7 F1 circuit trajectories on 3 cm/px SLAM map](../assets/msc/bench-track7-f1.png)

| Linear Velocity $v(s)$ | Steering Angle $\delta(s)$ |
| :---: | :---: |
| ![Track 7 velocity profile](../assets/msc/bench-track7-vel.png) | ![Track 7 steering profile](../assets/msc/bench-track7-steer.png) |

![Track 7 minimum 360° LiDAR clearance](../assets/msc/bench-track7-lidar.png)

- **Fastest lap:** B-Spline completes the 40.5 m circuit in **`56.76 s`** (`3.03 s` faster than Nav2's `59.79 s`, `0` jerks) by smoothly apexing corners within costmap bounds (`30.1 cm` min clearance).
- **Highest precision & calmest steering:** Hybrid A\* finishes in `58.03 s` with **`4.4 cm`** all-sample (`4.5 cm` active) RMS CTE and `0.13 rad/s` (`7.4 °/s`, `-60.8%` vs. Nav2, `0` jerks). One inner apex produces a `22.6 cm` lateral LiDAR reading outside the frontal E-Stop cone with zero wall contact.
- **Nav2 baseline:** Spends `11%` of the lap pinned at `±28.6°`, drops to `0.30–0.34 m/s` at sharp polygon vertices, and logs **`19` servo jerks**.

---

## 4. Key Engineering Takeaways

1. **100% completion (`7/7`) requires 3D kinematic planning with reversing:** Forward-only planners fail structurally whenever free corridor width falls below the turning diameter. Hybrid A\* solves all 7 tracks while staying `1.41 s` faster than Nav2 on average across shared tracks.
2. **$C^2$ B-Spline delivers `>580×` faster planning and zero servo jerks:** Across completed tracks, B-Spline averages **`0.57 ms`** (`0.21–0.92 ms`) versus `335.2 ms` for Nav2 A\*, cuts steering rate in half, removes all `56` servo jerks (`0` across all 7 tracks), and sets the fastest time on every forward-only track (`25.89 s` mean).
3. **Sub-millisecond control loop & centimeter-level tracking:** Both custom C++17 controllers run in **`< 0.3 ms`** per cycle (`0.078 ms` on Raspberry Pi 5 — `0.16%` of the 50 ms budget at 20 Hz). Hybrid A\* achieves `2.8–4.4 cm` RMS CTE on Tracks 1, 2, and 7 while planning full 3D paths in `1.55–4.45 ms`.
4. **Independent reactive safety is non-negotiable:** Operating `LiDAR E-Stop` directly on raw `/ldlidar_node/scan` — decoupled from `map → odom` TF — stopped the vehicle safely at `23.4 cm` on Track 5 and also prevented wall collisions during early Track 1 SLAM loop-closure bugs.
5. **Hardware-algorithm co-design drove stability:** Replacing the weak SG-5010 servo, imposing $a_{y,\max} = 0.46\text{ m/s}^2$, reserving planning curvature margin ($R_{\text{plan}} \approx 0.71\text{ m}$ vs. physical $0.48\text{ m}$), adding gyroscopic yaw damping, and tuning `slam_toolbox` to 1:10 scale mattered as much as the choice of planner.

---

## 5. Honest Engineering Limitations

1. **2D LiDAR elevation blindspot:** A single horizontal scan plane at $z \approx 17\text{ cm}$ cannot detect low floor obstacles (cables, curbs, thresholds) below the beam or overhanging structures above the chassis.
2. **2D SLAM perceptual aliasing in symmetric environments:** Single-plane LiDAR in repetitive corridors remains sensitive to loop-closure radius and correlation thresholds (`1.5 m` / `2.5 m` tuned specifically for 1:10 indoor geometry).
3. **Sensorless BLDC deadzone without wheel encoders:** On physical hardware, relying on 10 Hz `rf2o` laser odometry without direct axle-speed feedback leaves open-loop low-speed startup vulnerable to the Hobbywing ESC deadband (`~1560 µs`) and 911 W sensorless motor cogging in tight spaces.
4. **15° heading discretization in Hybrid A\*:** Using 24 heading bins (`15°` steps) keeps 3D search under `4.5 ms`, but on open pillar-avoidance courses (`T4`) the quantized primitives still trail $C^2$ B-Spline in lap time and steering smoothness.

---

## 6. Future Roadmap

1. **Hybrid A\* + $C^2$ B-Spline Fusion & AMCL Localization:** Use Hybrid A\* to generate kinematically feasible forward/reverse topology, then post-smooth each unidirectional segment through the `Eigen3` $C^2$ B-Spline optimizer while pinning cusps; add optional AMCL switching when running on pre-mapped tracks.
2. **Magnetic Rear-Axle Encoders + Closed-Loop Velocity PID:** Add hall/magnetic encoders to the rear axle, feed wheel velocity into `robot_localization` EKF, and close a low-level speed PID loop on the microcontroller to linearize the ESC deadband.
3. **3D RGB-D Perception & Nonlinear MPC (NMPC):** Add a depth camera for full 3D obstacle avoidance and replace geometric Pure Pursuit with NMPC modeling lateral tire dynamics and slip at higher cornering speeds.
4. **32-Bit MCU with Native `micro-ROS` & Power Telemetry:** Migrate the real-time layer from the 8-bit ATmega328P to a 32-bit MCU running native `micro-ROS` while streaming live 4S LiPo pack voltage and traction current into ROS 2 diagnostics.

---

> **Explore the data interactively:** Open the **[Interactive Trajectory & Benchmark Explorer](../site/index.html)** (or visit [rem421.github.io/autonomous-rc-vehicle](https://rem421.github.io/autonomous-rc-vehicle/)) to step through Hybrid A\* smoothing and inspect the 7-track telemetry directly in your browser.

[← Chapter 3: Perception & Navigation Algorithms](./03-perception-and-navigation-algorithms.md) | [Back to README](../README.md)
