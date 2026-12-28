# Autonomous 1:10 Ackermann RC Vehicle

**From a custom 3D-printed 1:10 RC car and 2.4 GHz RF link (B.Sc.) to an encoderless, C++17 ROS 2 autonomous vehicle with a NixOS ground station, custom SLAM/IMU drivers, and benchmarked trajectory planners (M.Sc.).**

Two consecutive theses at AGH University of Krakow combined into one continuous hardware-and-software engineering build: mechanical CAD, 4S LiPo/BLDC power electronics, bare-metal ATmega328P firmware, Linux ARM64 + declarative NixOS infrastructure, and a 7-node C++17 ROS 2 Jazzy navigation stack evaluated across 21 Gazebo runs.

<p align="center">
  <a href="https://rem421.github.io/autonomous-rc-vehicle/"><strong>Live Interactive Visualizer &amp; Benchmark Explorer</strong></a> &nbsp;·&nbsp;
  <a href="docs/01-hardware-and-rf-platform.md">Ch. 1: Hardware &amp; RF</a> &nbsp;·&nbsp;
  <a href="docs/02-system-architecture-and-nixos.md">Ch. 2: Architecture &amp; NixOS</a> &nbsp;·&nbsp;
  <a href="docs/03-perception-and-navigation-algorithms.md">Ch. 3: Perception &amp; Planners</a> &nbsp;·&nbsp;
  <a href="docs/04-benchmarks-and-results.md">Ch. 4: 7-Track Benchmarks</a> &nbsp;·&nbsp;
  <a href="src/ros2_ws/src/rc_autonomy/">C++17 Source</a>
</p>

<p align="center">
  <img src="assets/msc/platform-real-world.jpg" alt="1:10 Ackermann autonomous vehicle with Raspberry Pi 5, 2D LiDAR D300/LD19, BNO085 IMU, AVR controller, and custom RF transmitter" width="48%">
  &nbsp;
  <img src="assets/msc/arch-end-to-end.png" alt="End-to-end distributed ROS 2 Jazzy, NixOS workstation, Raspberry Pi 5, and ATmega328P fail-safe architecture" width="48%">
</p>

---

## Why This Project Matters: Full Vertical Scope

Most student autonomy stacks start by bolting a LiDAR onto a commercial RC car with factory steering, factory radio, and wheel encoders already solved. Here, the entire vertical stack — mechanical, electrical, embedded, Linux systems, and motion planning — was designed, built, debugged, and measured end to end:

| Layer | Engineering Deliverables | Verified Key Specs |
| :--- | :--- | :--- |
| **1. Mechanics & CAD** *(B.Sc.)* | 3-segment Fusion 360 PLA chassis, 5:1 herringbone gearbox, 4-ball Rzeppa CV half-shafts, Ackermann bellcrank steering | `1:10` scale, wheelbase $L = 0.26\text{ m}$, $\delta_{\max} = \pm 0.50\text{ rad}$ ($R_{\min} \approx 0.48\text{ m}$) |
| **2. Power & Actuation** *(B.Sc. → M.Sc.)* | Dual-rail 4S LiPo distribution, 120 A Hobbywing ESC + 911 W BLDC motor, 5 V buck rail, digital servo upgrade | `2× 4S` (`15.2 V`, `13,000 mAh` parallel), Miuzei `25 kg` servo, zero wheel encoders |
| **3. Bare-Metal AVR Firmware** *(B.Sc. → M.Sc.)* | Custom ATmega328P handheld transmitter & onboard transceiver over SPI (`NRF24L01+`), UART, and 16-bit `Timer1` PWM | `250 kbps` RF, `115200 bps` UART, hardware `MANUAL/AUTO` switch, dual `500 ms` watchdogs |
| **4. Compute & NixOS Ops** *(M.Sc.)* | Raspberry Pi 5 (Ubuntu 24.04 ARM64) + declarative NixOS workstation (Podman/Distrobox NVIDIA OpenGL) + unicast DDS | `8.1%` CPU, `263.4 MB` RAM, `57°C` on RPi 5; `ROS_STATIC_PEERS` bypassing router multicast blocks |
| **5. C++17 Perception & Planning** *(M.Sc.)* | 7-node ROS 2 Jazzy package: native I2C CEVA SH-2 IMU driver, `rf2o` + EKF + 1:10 SLAM, $C^2$ B-Spline (`Eigen3`), 3D Hybrid A\* | `50.03 Hz` IMU, `0.21–0.92 ms` B-Spline, `1.55–4.45 ms` Hybrid A\*, `< 0.3 ms` control loop |
| **6. Empirical Benchmarking** *(M.Sc.)* | 7 custom Gazebo Harmonic tracks (`21` automated runs, 20 Hz 15-column CSV logger) + interactive browser explorer | `7/7` (`100%`) completion for Hybrid A\*, `0` vs. `56` servo jerks for B-Spline, `23.4 cm` E-Stop save |

> **Interactive Explorer:** Open **[rem421.github.io/autonomous-rc-vehicle](https://rem421.github.io/autonomous-rc-vehicle/)** in any browser (zero external dependencies) to step through the Hybrid A\* smoothing kernel iteration-by-iteration, tune the $C^2$ B-Spline solver live, and replay all 21 logged Gazebo runs with synchronized steering and velocity telemetry.

---

## Chapter 1 — Physical Platform, Power Electronics & 2.4 GHz RF Control (B.Sc.)

> **Full deep dive:** [`docs/01-hardware-and-rf-platform.md`](docs/01-hardware-and-rf-platform.md)  
> *B.Sc. thesis at AGH University of Krakow, co-authored with Michał Glos (who led mechanical CAD and vehicle wiring; I designed the handheld transmitter schematic, assembled and soldered the transmitter electronics, developed the embedded transmitter/receiver firmware with Michał's assistance, and assisted with full-vehicle assembly).*

The project began by building a 1:10 Ackermann RC car from bare filaments, bearings, and ATmega328P microcontrollers. Instead of printing a fragile monolithic tub, the Fusion 360 chassis splits into **three modular segments** clamped together by four `3 mm` steel threaded rods so damaged parts can be swapped individually. Behind the central battery bay sits a `911 W` D3548 brushless motor driving a 3D-printed **5:1 double-helical (herringbone) gearbox** (`10T`/`50T`, chosen to cancel axial thrust) and custom **4-ball Rzeppa constant-velocity half-shafts** (`4 mm` steel balls, `6802-2RS` bearings) that keep angular velocity smooth across independent rear suspension travel.

Power is split cleanly into a high-current propulsion bus (`2× 4S` `15.2 V` `6500 mAh` LiPo packs in parallel feeding a `120 A` continuous / `760 A` peak Hobbywing QuicRun WP 10BL120 G2 ESC) and regulated low-voltage rails (`6 V` ESC BEC for steering, dedicated `15.2 V → 5 V` buck converter for digital logic). Manual driving runs over a custom-soldered **2.4 GHz handheld transmitter** (Arduino Nano, dual joysticks, trim resistor ladder, SSD1306 OLED, and `NRF24L01+ PA/LNA`) talking to an onboard ATmega328P receiver at `250 kbps` (`AutoAck=false`, fixed 8-byte struct, `1000 ms` fail-safe neutral timeout).

| Finished 1:10 Physical Vehicle | Custom 2.4 GHz Handheld Transmitter | Complete Vehicle Wiring Schematic |
| :---: | :---: | :---: |
| ![Finished physical 1:10 RC vehicle front view](assets/bsc/vehicle-front.jpg) | ![Assembled custom handheld 2.4 GHz RF transmitter](assets/bsc/transmitter-assembled.jpg) | ![Complete onboard vehicle wiring schematic](assets/bsc/schematic-vehicle.png) |

Crucially, Phase 1 was never designed as a dead-end RC toy: the central chassis included a quick-access four-screw mount for a **Raspberry Pi 5**, a regulated `5 V` rail, and spare clearances for a `360°` LiDAR. Once the physical vehicle and radio link were reliable, the next challenge was promoting that chassis into a distributed, fail-safe autonomous testbed without giving up manual override.

---

## Chapter 2 — Autonomous System Architecture & NixOS Ground Station (M.Sc.)

> **Full deep dive:** [`docs/02-system-architecture-and-nixos.md`](docs/02-system-architecture-and-nixos.md)  
> *M.Sc. thesis at AGH University of Krakow (solo author).*

Turning the B.Sc. car into an autonomous ROS 2 Jazzy platform required four targeted hardware and systems upgrades rather than a redesign:

- **Perception & compute stack:** Mounted a **Raspberry Pi 5 (8 GB, Ubuntu 24.04 ARM64)** on the upper deck with an elevated **D300/LD19 2D LiDAR** (`230400 bps`, `10 Hz`, pinned via `udev` to `/dev/ldlidar`), an **Adafruit BNO085 IMU** wired strictly to the `3.3 V` `/dev/i2c-1` bus (`0x4A`, `400 kHz` I2C clock-stretching config for the SH-2 coprocessor), and a faster **Miuzei 25 kg metal-gear digital servo** replacing the Phase 1 SG-5010 to eliminate steering phase lag.
- **Hard real-time AVR fail-safe (`src/firmware/receiver_autonomy/`):** Swapping the onboard receiver to a pin-compatible **Arduino Nano** (`/dev/arduino_rc`, `115200 bps` USB-UART) kept actuation decoupled from Linux. The firmware (`5,754 B` Flash, `298 B` RAM) enforces a hardware **`MANUAL / AUTO` override** on transmitter switch `AUX1`, dual **`500 ms` radio and UART watchdogs** that immediately drop `Timer1` PWM to neutral (`1500 µs`) if ROS 2 stalls, and piecewise-linear **Hobbywing ESC deadband compensation** (`1554–1610 µs` forward, `1446–1390 µs` reverse) for controllable indoor launches.
- **Declarative NixOS ground station (`src/workstation/nixos/ros2-rpi.nix`):** Rather than polluting the host OS or maintaining brittle dual-boot scripts, the ground station runs a declarative **NixOS** module with rootless Podman + **Distrobox** (`osrf/ros:jazzy-desktop`) and NVIDIA OpenGL passthrough for Gazebo Harmonic and `RViz2`. Because the lab ZTE Wi-Fi router silently dropped UDP multicast discovery packets, distributed DDS communication runs over explicit unicast (`ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `ROS_STATIC_PEERS`).
- **7-node C++17 ROS 2 stack:** All onboard nodes — `bno085_imu_node`, `bspline_trajectory_node`, `hybrid_astar_node`, `pure_pursuit_node`, `twist_mux_node` (priority arbitration `E-Stop 100 > Teleop 50 > Nav 10`), `serial_bridge_node`, and `nav_benchmark_logger` — are compiled as native `-DCMAKE_BUILD_TYPE=Release` C++17 binaries. Under full SLAM, EKF, and autonomous control on Raspberry Pi 5, the stack uses **`8.1%` CPU**, **`263.4 MB` RAM**, and holds **`57°C`** (`56.8–57.3°C`).

With the compute, networking, and safety layers running with ample headroom, the core algorithmic problem came into focus: how to localize accurately without wheel encoders and plan smooth, collision-free Ackermann trajectories — including reverse maneuvers when a corridor turns into a dead end.

---

## Chapter 3 — Encoderless Perception & Trajectory Planning Algorithms

> **Full deep dive:** [`docs/03-perception-and-navigation-algorithms.md`](docs/03-perception-and-navigation-algorithms.md)

### Encoderless Localization (`rf2o` + Native C++17 SH-2 IMU + 1:10 SLAM)

Because the 3D-printed drivetrain carries **no wheel encoders**, pose estimation combines **`rf2o_laser_odometry`** (`10 Hz`, patched with explicit non-zero pose/twist covariances so EKF does not infinitely over-trust laser yaw) with a **native C++17 I2C driver** wrapping the official C99 CEVA SH-2 library (`bno085_imu_node.cpp`, publishing magnetometer-free `SH2_GAME_ROTATION_VECTOR` at **`50.03 Hz`** to stay immune to the 911 W motor's magnetic field). Fusing both in a `30 Hz` `robot_localization` EKF cut position variance from `0.02 m²` to **`0.0128 m²`**, while tuning `slam_toolbox` (`3 cm/px`) loop-closure windows down to 1:10 scale (`1.5 m` / `2.5 m`) eliminated false loop closures across symmetric corridors.

### Three Navigation Stacks Compared on the Same Chassis

Standard ROS 2 Nav2 works well for differential-drive robots, but an Ackermann car ($L = 0.26\text{ m}$, $R_{\min} \approx 0.48\text{ m}$) punishes jagged grid paths with servo saturation and stalls permanently in tight dead ends. To isolate what each layer of custom kinematic planning buys, three stacks were built and evaluated on identical costmaps (`3 cm/px`, `0.38 m` inflation) and lateral acceleration limits ($a_{y,\max} = 0.46\text{ m/s}^2$):

1. **P1 — Nav2 Baseline (`NavfnPlanner` A\* + `RegulatedPurePursuitController`):** Standard forward-only grid A\* (`265–1420 ms` planning) that generates $0^\circ/45^\circ/90^\circ$ kinks, drives the servo into its $\pm 28.6^\circ$ stops, and cannot reverse out of traps.
2. **P2 — Custom C++17 $C^2$ B-Spline (`Eigen3`) + Adaptive Pure Pursuit:** Solves $(\mathbf{I} + \lambda \mathbf{D}_2^\top \mathbf{D}_2)\mathbf{P} = \mathbf{Q}$ with `Eigen::PartialPivLU`, evaluates a clamped cubic B-spline ($k=3$), and automatically backs off smoothing if any point enters high-cost cells (`cost >= 50`). It cuts peak curvature by **`-78.0%`** in **`0.21–0.92 ms`** and pairs with speed-adaptive lookahead $L_d(v)$, gyroscopic yaw damping ($-k_d\,\omega_z$), a `2.00 rad/s` steering slew limiter, and a transform-independent frontal **`LiDAR E-Stop`** (`< 26 cm`).
3. **P3 — Custom C++17 3D Hybrid A\* with Reversing:** Searches continuous state space $(x, y, \theta)$ (`15°` heading bins, `6` forward/reverse Ackermann motion primitives at $R_{\text{plan}} \approx 0.71\text{ m}$, 3-point chassis collision footprint) followed by a cusp-preserving 6-iteration path smoother in **`1.55–4.45 ms`**. A bidirectional Pure Pursuit controller executes a `0.5 s` neutral pause at every gear-change cusp and flips the reactive **`LiDAR E-Stop`** cone between front and rear (`< 24 cm`).

| P2 — Custom $C^2$ B-Spline + Adaptive Pure Pursuit | P3 — Custom 3D Hybrid A\* with Reversing |
| :---: | :---: |
| ![C2 B-Spline and Adaptive Pure Pursuit architecture](assets/msc/arch-bspline.png) | ![3D Hybrid A* with reversing architecture](assets/msc/arch-hybrid-astar.png) |

> ### Try the Algorithms Live in Your Browser
> **[Launch the Interactive Visualizer & Benchmark Explorer → `https://rem421.github.io/autonomous-rc-vehicle/`](https://rem421.github.io/autonomous-rc-vehicle/)**
>
> - **Hybrid A\* Step 6 Smoother:** Scrub iterations `0 → 6`, toggle the 3-point chassis collision checker, inspect live midpoint formulas and frozen `START / CUSP / GOAL` anchors, and watch Ackermann steering demand drop in real time.
> - **$C^2$ Cubic B-Spline Solver:** Adjust smoothing weight $s$ and lateral acceleration cap $a_{y,\max}$ across 90° turns, chicanes, and obstacle corridors with automatic costmap safety backoff.
> - **7-Track Gazebo Replay Dashboard:** Replay all 21 logged trajectories side by side on exact Gazebo SDF layouts with synchronized 20 Hz steering and velocity plots.

![Hybrid A* Step 6 cusp-preserving path smoothing diagram](assets/msc/hybrid-smoothing-step6.png)

Putting all three planners on the same simulated vehicle, costmap, and live SLAM pipeline turned architectural trade-offs into reproducible numbers across seven distinct test tracks.

---

## Chapter 4 — 7-Track Gazebo Benchmark & Key Results

> **Full deep dive, all 21 runs & per-track plots:** [`docs/04-benchmarks-and-results.md`](docs/04-benchmarks-and-results.md)  
> **Raw 20 Hz telemetry logs & manifest:** [`benchmarks/suite_final_7tracks_ay046/`](benchmarks/suite_final_7tracks_ay046/results_manifest.csv)

All three variants ran autonomously across **7 Gazebo Harmonic tracks** (`T1 Speed`, `T2 90° Corners`, `T3 Chicane`, `T4 Obstacles`, `T5 Cul-de-Sac Trap`, `T6 6-Gate Slalom`, `T7 40.5 m F1 Circuit`) — **21 runs total** logged at `20 Hz` by [`nav_benchmark_logger.cpp`](src/ros2_ws/src/rc_autonomy/src/nav_benchmark_logger.cpp):

### Summary Metrics Across 7 Tracks (`suite_final_7tracks_ay046`)

| Planner Stack | Tracks Passed | Avg Time *(6 shared)* | Avg Dist *(6 shared)* | Avg RMS CTE *(6 shared)* | Mean $\|\dot{\delta}\|$ *(6 shared)* | Servo Jerks `>120°/s` *(6 shared)* | Plan Latency *(range)* | Control Loop *(avg)* |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **P1 — Nav2 A\*** | 6 / 7 (85.7%) | 27.83 s | 16.81 m | 5.1 cm | 0.28 rad/s | 56 *(19 on F1)* | 265–1420 ms | 0.20 ms |
| **P2 — Custom $C^2$ B-Spline** | 6 / 7 (85.7%) | **25.89 s** | **16.44 m** | 9.5 cm | 0.14 rad/s | **0** | **0.21–0.92 ms** | **0.13 ms** |
| **P3 — Custom 3D Hybrid A\*** | **7 / 7 (100%)** | 26.42 s | 16.70 m | **4.9 cm** | **0.13 rad/s** | 1 | 1.55–4.45 ms | 0.15 ms |

*Averages cover the six tracks completed by all three stacks (`T1–T4, T6, T7`) over all logged CSV telemetry samples; active-motion filtering (`|v| > 0.015 m/s`, shown in the thesis summary plots) yields `-51.3%` steering rate for B-Spline and `-54.5%` for Hybrid A\*. Full per-track numbers are in [Chapter 4](docs/04-benchmarks-and-results.md).*

![Overall 7-track benchmark summary metrics across P1, P2, and P3](assets/msc/bench-summary-metrics.png)

| Track 5 — Cul-de-Sac Reverse Escape (`1.25 m` Pocket) | Track 7 — `40.5 m` Polygonal F1 Circuit (15 Corners) |
| :---: | :---: |
| ![Track 5 cul-de-sac trajectories showing Hybrid A* reverse exit vs B-Spline E-Stop and Nav2 timeout](assets/msc/bench-track5-trap.png) | ![Track 7 F1 circuit trajectories across all three planners](assets/msc/bench-track7-f1.png) |

### Honest Engineering Takeaways

- **Only 3D Hybrid A\* solves non-holonomic traps (`100%`, 7/7):** Inside Track 5's `1.25 m` pocket, Nav2 stalls until its `50.00 s` `TIMEOUT`. B-Spline tries to turn forward, crosses the `26 cm` safety cone, and is halted without contact at **`23.4 cm`** by the independent `LiDAR E-Stop`. Hybrid A\* plans a 3D reverse exit in `4.45 ms`, reverses at `-0.35 m/s`, pauses `0.5 s` at the cusp, and completes the track in **`17.81 s`** (`28.1 cm` min clearance).
- **Custom $C^2$ B-Spline is the fastest and smoothest on forward tracks:** It plans **>580× faster** than Nav2 (`0.57 ms` vs. `335.2 ms` mean), removes every single steering jerk (`0` vs. `56`), wins the obstacle corridor by **`-22.7%`** (`11.16 s`, `3.0 cm` RMS CTE), and sets the fastest F1 lap (**`56.76 s`**, `3.03 s` ahead of Nav2). Its trade-off is larger corner-cutting CTE (`9.5 cm` average) on wide turns where smoothing trades centerline adherence for lower curvature.
- **Hybrid A\* delivers the tightest tracking (`2.8 cm` T1, `3.5 cm` T2, `4.4 cm` T7 RMS CTE)** with `0.13 rad/s` steering rate, though its `15°` discrete heading lattice is slightly less fluid than a $C^2$ spline through open pillar slaloms (T4).
- **Real hardware limitations remain clear:** Without wheel encoders, low-speed indoor starts remain sensitive to the sensorless 911 W BLDC deadband; a single horizontal 2D LiDAR cannot see low curbs or overhanging obstacles; and combining Hybrid A\* reversing with $C^2$ B-Spline smoothing on forward segments is the natural next iteration.

---

## Repository Structure & Quick Build

```text
autonomous-rc-vehicle/
├── README.md                                 # Project overview (this file)
├── docs/                                     # 4-chapter technical narrative (B.Sc. + M.Sc.)
│   ├── 01-hardware-and-rf-platform.md        # 3D-printed chassis, 5:1 gearbox, Rzeppa CV, RF link
│   ├── 02-system-architecture-and-nixos.md   # RPi 5 upgrade, AVR fail-safe, NixOS ground station
│   ├── 03-perception-and-navigation-algorithms.md # SH-2 IMU, EKF, 1:10 SLAM, B-Spline, Hybrid A*
│   └── 04-benchmarks-and-results.md          # 7-track 21-run Gazebo benchmark, limitations, roadmap
├── site/index.html                           # Self-contained interactive explorer (GitHub Pages)
├── assets/
│   ├── bsc/                                  # 25 B.Sc. photos, Fusion 360 CAD renders & schematics
│   └── msc/                                  # 25 M.Sc. architecture diagrams & benchmark plots
├── src/
│   ├── ros2_ws/src/rc_autonomy/              # Native C++17 ROS 2 Jazzy package (7 nodes + SH-2)
│   ├── firmware/receiver_autonomy/           # ATmega328P dual-mode RF/UART fail-safe firmware
│   └── workstation/nixos/ros2-rpi.nix        # Declarative NixOS + Podman/Distrobox ground station
├── benchmarks/suite_final_7tracks_ay046/     # Manifest + 21 raw 20 Hz telemetry CSV logs
└── sim/
    ├── maps/                                 # 3 cm/px occupancy grids (.pgm/.yaml) for T1–T8 & SLAM
    └── worlds/                               # Gazebo Harmonic SDF worlds for T1–T8 & indoor room
```

### Build & Run (ROS 2 Jazzy — Raspberry Pi 5 or NixOS Distrobox)

```bash
# 1. Build the native C++17 ROS 2 package
source /opt/ros/jazzy/setup.bash
cd src/ros2_ws
colcon build --packages-select rc_autonomy --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 2. Install deterministic USB-UART udev rules (/dev/arduino_rc)
sudo cp src/rc_autonomy/config/99-arduino-rc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

# 3. Launch onboard perception, SLAM/EKF, actuation, and chosen planner
ros2 launch rc_autonomy bringup_sensors.launch.py
ros2 launch rc_autonomy slam_ekf.launch.py
ros2 launch rc_autonomy teleop_control.launch.py
ros2 launch rc_autonomy nav_compare.launch.py variant:=hybrid   # nav2 | custom | hybrid
```

### Flash AVR Fail-Safe Firmware (Arduino Nano / ATmega328P)

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old src/firmware/receiver_autonomy
arduino-cli upload  -p /dev/arduino_rc --fqbn arduino:avr:nano:cpu=atmega328old src/firmware/receiver_autonomy
```

---

## Related Repositories

- **Raspberry Pi 5 provisioning scripts (SSH, ROS 2, LiDAR, `systemd`):** [`rem421/my-rpi-scripts`](https://github.com/rem421/my-rpi-scripts)
- **Frozen M.Sc. thesis source snapshot:** [`rem421/rc-ackermann-autonomy`](https://github.com/rem421/rc-ackermann-autonomy)
- **Original B.Sc. thesis archive:** [`rem421/praca-inzynierska-rc-car`](https://github.com/rem421/praca-inzynierska-rc-car)
