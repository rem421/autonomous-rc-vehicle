[← Chapter 2: System Architecture & NixOS](./02-system-architecture-and-nixos.md) | [README](../README.md) | [Chapter 4: Benchmarks & Results →](./04-benchmarks-and-results.md)

# Chapter 3 — Encoderless Perception, Algorithm Selection & Trajectory Planning

With the distributed Raspberry Pi 5 + NixOS architecture verified at 8.1% CPU load, two physical constraints dictated every algorithmic decision in the navigation stack:

1. **No wheel encoders:** The 3D-printed 5:1 herringbone drivetrain and Rzeppa half-shafts carry no optical or magnetic wheel encoders. All translational motion must be estimated from the 2D LiDAR and fused with inertial rotation measurements.
2. **Non-holonomic Ackermann geometry:** With wheelbase $L = 0.26\text{ m}$ and front-wheel steering limit $\delta_{\max} = \pm 0.50\text{ rad}$ ($\approx \pm 28.6^\circ$), the vehicle cannot rotate in place and has a minimum turning radius of $R_{\min} = L / \tan(\delta_{\max}) \approx 0.48\text{ m}$.

---

## 1. Encoderless Perception & Localization Pipeline

### Native C++17 I2C CEVA SH-2 Driver (`bno085_imu_node`)

Rather than relying on high-overhead Python I2C wrappers, [`bno085_imu_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/bno085_imu_node.cpp) wraps the official C99 [`ceva-dsp/sh2`](../src/ros2_ws/src/rc_autonomy/third_party/sh2/) sensor hub library directly over Linux `/dev/i2c-1` (`sh2_Hal_t`):

- **Zero-extra-wire SHTP soft reset:** `halOpen()` writes the 5-byte SHTP Executable reset packet (`{5, 0, 1, 0, 1}`) over I2C, removing the need for a dedicated GPIO `RST` line. If the sensor resets mid-run (`SH2_RESET`), `serviceCallback()` automatically re-enables all sensor reports.
- **Magnetometer-free 6-DoF orientation:** The driver configures `SH2_GAME_ROTATION_VECTOR` (gyroscope + accelerometer fusion inside the SH-2 coprocessor) alongside `SH2_GYROSCOPE_CALIBRATED` and gravity-compensated `SH2_LINEAR_ACCELERATION`. Excluding the magnetometer prevents heading distortion from the 911 W BLDC traction motor and high-current LiPo wiring.
- **Deterministic timing & QoS:** `sh2_service()` polls at 500 Hz (2 ms wall timer) to drain SHTP packets without blocking shutdown. On Raspberry Pi 5, `/imu/data` publishes at **`50.03 Hz`** ($\sigma = 1.21\text{ ms}$, frame `imu_link`) using `Reliable` QoS (compatible with both `Reliable` and `Best Effort` subscribers) alongside `/imu/pose` (`PoseStamped`) for instant 3D axis inspection in `RViz2`.

### Laser Odometry (`rf2o`), EKF Fusion & Two Real Integration Fixes

Translational odometry is computed at **10 Hz** by `rf2o_laser_odometry` (compiled from source on the `ros2` branch with `publish_tf = false` so EKF remains the single authority for `odom → base_footprint`). Bringing up the full perception pipeline exposed two non-obvious bugs:

1. **Duplicate `robot_state_publisher` conflict:** The vendor `ldlidar_bringup.launch.py` spawns its own `ldlidar_state_publisher`, overwriting `/robot_description` and breaking the vehicle's URDF TF tree. Loading `ldlidar::LdLidarComponent` directly into `component_container_isolated` inside [`bringup_sensors.launch.py`](../src/ros2_ws/src/rc_autonomy/launch/bringup_sensors.launch.py) restored a single authoritative `robot_state_publisher` driven by [`rc_car.urdf.xacro`](../src/ros2_ws/src/rc_autonomy/urdf/rc_car.urdf.xacro).
2. **All-zero covariance matrices in `rf2o`:** Inspecting `CLaserOdometry2DNode.cpp` revealed that `rf2o` left `pose.covariance` and `twist.covariance` at `0.0`. `robot_localization` clamps zero variances to $10^{-9}$, causing the EKF to trust noisy laser-derived heading infinitely over the BNO085 IMU. Patching explicit diagonal covariances ($\sigma_x^2 = \sigma_y^2 = 0.02$, $\sigma_\psi^2 = 0.05$, $\sigma_{v_x}^2 = \sigma_{v_y}^2 = 0.05$, $\sigma_{\omega_z}^2 = 0.08$) restored balanced sensor weighting.

In [`config/ekf.yaml`](../src/ros2_ws/src/rc_autonomy/config/ekf.yaml), `ekf_filter_node` runs at **30 Hz** (`two_d_mode: true`), fusing `(x, y, vx, vy, vyaw)` from `/odom_rf2o` with relative `yaw` and `vyaw` (`imu0_relative: true`) from `/imu/data`. On the physical vehicle, EKF fusion reduced position variance from `0.02 m²` (raw `rf2o`) down to **`0.0128 m²`**.

### 1:10-Scale `slam_toolbox` & Solving Corridor Perceptual Aliasing

[`config/slam_toolbox.yaml`](../src/ros2_ws/src/rc_autonomy/config/slam_toolbox.yaml) runs online asynchronous mapping at `0.03 m/px` resolution (`minimum_travel_distance: 0.10 m`, `map_update_interval: 1.0 s`).

During early Track 1 testing, `slam_toolbox`'s default warehouse-scale loop-closure window (`3.0 m` search distance / `8.0 m` search space) caused severe **perceptual aliasing**: two parallel straight corridors separated by `2.25 m` looked geometrically identical to a 2D LiDAR, causing false loop closures that stitched the corridors on top of each other. Scaling the loop-closure window down to 1:10 geometry eliminated the fault completely:

- `loop_search_maximum_distance: 1.5` (m)
- `loop_search_space_dimension: 2.5` (m)
- `loop_match_minimum_chain_size: 12`
- `loop_match_minimum_response_coarse: 0.60`, `loop_match_minimum_response_fine: 0.70`

![Encoderless EKF + slam_toolbox 3 cm/px occupancy map generated in a furnished indoor room](../assets/msc/slam-room-gazebo.png)

---

## 2. Why Three Navigation Approaches Were Built and Compared

A standard ROS 2 Nav2 setup works out of the box for differential-drive indoor robots, but Ackermann cars impose hard curvature bounds, actuator slew limits, and reversing requirements in tight spaces. To measure where off-the-shelf Nav2 breaks down — and what each layer of custom kinematic engineering actually buys — three approaches were implemented and tested on the **exact same** chassis, costmap (`3 cm/px`, `0.38 m` inflation), and live `slam_toolbox` localization:

| Variant | Planner + Controller | Reversing | Lookahead $L_d$ | Safety Brake |
| :--- | :--- | :---: | :---: | :--- |
| **P1 — Nav2 Baseline** | `NavfnPlanner` (A\*) + `RegulatedPurePursuitController` | Off | Fixed `0.50 m` | Costmap collision check only |
| **P2 — Custom $C^2$ B-Spline** | A\* → `bspline_trajectory_node` (`Eigen3`) + `pure_pursuit_node` | Off | Adaptive `0.48–0.74 m` | Frontal `LiDAR E-Stop` (`< 26 cm`) |
| **P3 — Custom 3D Hybrid A\*** | `hybrid_astar_node` (`(x, y, θ)`, 6 arcs) + bidirectional `pure_pursuit_node` | **On** (up to `0.35 m/s`) | Adaptive `0.48–0.74 m` (`0.42 m` rev) | Directional `LiDAR E-Stop` (`< 24 cm`) |

---

## 3. P1 — ROS 2 Nav2 Baseline (`NavfnPlanner` A\* + RPP)

Configured in [`config/nav2_baseline.yaml`](../src/ros2_ws/src/rc_autonomy/config/nav2_baseline.yaml), P1 pairs Nav2's `NavfnPlanner` (`use_astar: true`) with `RegulatedPurePursuitController` (`desired_linear_vel: 0.65 m/s`, `lookahead_dist: 0.50 m`, `allow_reversing: false`, `use_rotate_to_heading: false`, `regulated_linear_scaling_min_radius: 0.55 m`).

Empirical runs exposed three structural limitations on a 1:10 Ackermann platform:
1. **Discrete grid kinks saturate the servo:** Grid A\* outputs $0^\circ / 45^\circ / 90^\circ$ polylines with sharp curvature spikes. Following these kinks drives the steering servo repeatedly into its $\pm 28.6^\circ$ stops and causes abrupt speed drops (`0.23–0.34 m/s`) on corners.
2. **No reversing path topology:** With forward-only planning and `use_rotate_to_heading: false`, any cul-de-sac narrower than the vehicle's turning diameter produces an unrecoverable deadlock (`TIMEOUT`).
3. **High replanning overhead:** Full Behavior Tree + Nav2 server orchestration incurs `265–1420 ms` per planning cycle.

---

## 4. P2 — Custom C++17 $C^2$ B-Spline (`Eigen3`) + Adaptive Pure Pursuit

P2 keeps global topology discovery on the shared costmap but replaces raw grid polylines with a native C++17 curvature-continuous optimizer ([`bspline_trajectory_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/bspline_trajectory_node.cpp)) coupled to an Ackermann-tuned controller ([`pure_pursuit_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/pure_pursuit_node.cpp)).

![Architecture of P2: C2 B-Spline trajectory optimizer, adaptive Pure Pursuit controller, reactive LiDAR E-Stop, and twist_mux actuation layer](../assets/msc/arch-bspline.png)

### Four-Stage $C^2$ B-Spline Optimizer (`Eigen3`)

1. **Decimation:** Removes duplicates and enforces a minimum waypoint spacing of `0.08 m`.
2. **Penalized $C^2$ control-point smoothing:** Solves a linear system with second-difference roughness penalty $\mathbf{D}_2$ using `Eigen::PartialPivLU`, pinning start and goal poses:
   $$\left(\mathbf{I} + \lambda(s)\,\mathbf{D}_2^\top \mathbf{D}_2\right)\mathbf{P} = \mathbf{Q}, \qquad \lambda(s) = 25.0 \cdot s^2$$
3. **Clamped cubic B-spline evaluation ($k = 3$, $C^2$):** Evaluates recursive Cox-de Boor basis functions sampled every `0.05 m` and computes analytical tangent headings $\theta = \operatorname{atan2}(dy, dx)$.
4. **Iterative costmap safety check:** Every sampled point $(x, y)$ is projected onto `/global_costmap/costmap`. If any cell exceeds `cost_threshold = 50` (127 on the 0–254 costmap scale), smoothing weight $s$ (initially `0.5`) is decremented by `0.1` and re-solved, guaranteeing collision-free fallback down to the raw A\* path if required.

On Raspberry Pi 5 (78-point $90^\circ$ corner + chicane bench test), the complete optimization + costmap check executed in **`0.46 ms`** and reduced peak curvature $\kappa_{\max}$ from `28.28 m⁻¹` to `6.23 m⁻¹` (**`-78.0%`**).

![RViz2 visualization of P2 showing inflated costmap, raw red A* polyline, cyan C2 B-Spline curve, yellow lookahead point, and green EKF odometry trace](../assets/msc/rviz-bspline-sim.png)

### Adaptive Pure Pursuit, Calibration Insights & Reactive `LiDAR E-Stop`

`pure_pursuit_node` runs at **20 Hz** (`0.078 ms` per iteration on Raspberry Pi 5 — `0.16%` of the 50 ms cycle budget) and addresses four real-world control issues observed during calibration:

- **Velocity-scaled lookahead $L_d(v)$:**
  $$L_d(v) = \operatorname{clamp}\!\left(0.48 + 0.38\,|v|,\; 0.48,\; 0.74\right)\text{ m}$$
  During early tuning (before the servo upgrade), a fixed large lookahead ($L_d = 0.65\text{ m}$) combined with `0.28 m` inflation caused the lookahead point to jump across chicane corners and clip apexes (shown below). Reducing $L_d$ to `0.42 m` and raising inflation to `0.38 m` cut $\text{RMSE}_{\text{CTE}}$ by `51.6%` (`23.2 → 11.2 cm`) and $\text{CTE}_{\max}$ by `58.9%` (`67.9 → 27.9 cm`), at the cost of `+33.2%` steering increment variance. With the upgraded digital servo, velocity scaling keeps tight corner tracking at low speed while remaining calm on straights.
- **Gyroscopic yaw damping & actuator smoothing:**
  $$\kappa = \frac{2\,y_{\text{local}}}{L_d^2}, \qquad \delta_{\text{raw}} = \arctan(\kappa\,L) - k_d\,w_z\,\omega_z$$
  where $\omega_z$ is EKF/IMU yaw rate, $k_d = 0.14\text{ s}$ suppresses straight-line snaking, and $w_z = \max(0.25,\; 1 - |\delta_{\text{geom}}|/\delta_{\max})$ fades damping down in tight turns so maneuverability is preserved. Commands then pass through an EMA filter ($\alpha = 0.65$) and a slew-rate limiter ($\dot{\delta}_{\max} = 2.00\text{ rad/s}$ forward, `2.8 rad/s` reverse).
- **Physical lateral acceleration limit ($a_{y,\max} = 0.46\text{ m/s}^2$):** Target speed scales automatically with lookahead curvature ($V_{\text{target}} = \operatorname{clamp}(\sqrt{a_{y,\max} / |\kappa|},\, V_{\min},\, V_{\max})$) with a `1.4 m/s²` acceleration ramp, preventing tire slip and overshoot.
- **Independent reactive `LiDAR E-Stop`:** Monitors a $\pm 20^\circ$ cone directly on raw `/ldlidar_node/scan` — completely independent of `map → odom` TF or SLAM state. If $\ge 4$ beams fall below `0.26 m` (P2), the node latches `/estop` (priority `100` in `twist_mux`) until `/reset_estop` is published.

![RViz2 capture from early calibration showing corner cutting when oversized lookahead (0.65 m) jumped behind an obstacle apex under servo lag](../assets/msc/rviz-corner-cutting.png)

---

## 5. P3 — Custom C++17 3D Hybrid A\* $(x, y, \theta)$ with Reversing

Because both P1 and P2 remain forward-only, neither can escape a dead-end pocket narrower than the vehicle's turning diameter. [`hybrid_astar_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/hybrid_astar_node.cpp) implements a standalone C++17 3D kinematic Hybrid A\* planner (zero external solver dependencies) paired with bidirectional `pure_pursuit_node`.

![Architecture of P3: 3D Hybrid A* kinematic planner with 6 forward/reverse primitives, cusp gear-change pause, and directional LiDAR E-Stop](../assets/msc/arch-hybrid-astar.png)

### Three-Stage 3D Kinematic Planner & Bidirectional Tracking

1. **2D Holonomic-with-Obstacles Dijkstra Heuristic (`6 cm` grid):** Computes exact obstacle-aware distance-to-goal over `/global_costmap/costmap` before 3D expansion begins. Inside a cul-de-sac, the heuristic immediately points out the back of the pocket instead of wasting expansions against the front wall.
2. **3D $(x, y, \theta)$ Expansion over 6 Ackermann Primitives:** Discretizes state space into `8 cm` spatial cells and `24` heading bins (`15°` increments). Each expansion rolls out **6 kinematically feasible arcs** — three steering angles (`{-0.35, 0, +0.35} rad`) in both forward and reverse directions. Using $\delta_{\text{plan}} = \pm 0.35\text{ rad}$ ($R_{\text{plan}} \approx 0.71\text{ m}$) instead of the theoretical mechanical limit ($R_{\min} \approx 0.48\text{ m}$) reserves margin for finite servo transit time so the chassis never clips tight corners on exit. Every arc is collision-checked at three chassis footprint points (rear axle, center, front bumper) and weighted with explicit maneuver penalties (reverse `2.0×`, gear switch `+1.1`, steering change `+0.06`).
3. **Cusp-Preserving Smoothing & Gear-Segment Execution:** Each unidirectional segment runs 6 collision-checked smoothing iterations (`< 0.05 ms` overhead) while locking segment endpoints and direction-reversal **cusps** in place. Direction is encoded in `pose.position.z` (`+0.02` forward, `-0.02` reverse) on `/hybrid_plan`.

![Step 6 of Hybrid A*: cusp-preserving collision-checked segment smoothing maintaining exact gear-reversal points](../assets/msc/hybrid-smoothing-step6.png)

> **Interactive Visualizer:** Explore the Step-6 cusp-preserving smoothing algorithm and inspect all 7 benchmark tracks interactively in the browser via the **[Interactive Trajectory & Benchmark Explorer](../site/index.html)** (hosted on GitHub Pages at [rem421.github.io/autonomous-rc-vehicle](https://rem421.github.io/autonomous-rc-vehicle/)).

When `pure_pursuit_node` runs with `allow_reversing = true`:
- The incoming `/hybrid_plan` is partitioned into contiguous forward/reverse gear segments.
- At every **cusp**, the controller holds `v = 0` for a **`0.5 s` gear-change pause**, allowing the Hobbywing ESC to cross its neutral deadband cleanly and the steering servo to re-angle before moving in the opposite direction.
- During reverse segments, lookahead switches to fixed `0.42 m` at up to `-0.35 m/s` (maintaining exact Ackermann kinematics $\omega = (v/L)\tan\delta$), and the $\pm 20^\circ$ `LiDAR E-Stop` cone automatically flips to the rear bumper (`0.24 m` threshold so tight pocket exits are not falsely blocked).

---

With all three navigation stacks running natively in C++17 over identical perception and costmap layers, the next step is quantifying how they behave across geometry extremes — from high-speed straights and 6-gate slaloms to a dead-end trap and a 40.5 m F1 circuit.

**Next:** [Chapter 4 — 7-Track Gazebo Benchmark, Results, Limitations & Future Work →](./04-benchmarks-and-results.md)
