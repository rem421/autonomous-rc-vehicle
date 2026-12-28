[← Chapter 1: Hardware & RF Platform](./01-hardware-and-rf-platform.md) | [README](../README.md) | [Chapter 3: Perception & Navigation Algorithms →](./03-perception-and-navigation-algorithms.md)

# Chapter 2 — System Architecture, Hardware Upgrade & NixOS Ground Station

Phase 1 delivered a mechanically stiff 1:10 Ackermann RC platform with dual-rail power distribution, a 5:1 herringbone drivetrain with Rzeppa joints, and a custom 2.4 GHz RF control link. Phase 2 — the M.Sc. thesis (*"Perception System for an RC Vehicle with Autonomous Navigation"*, AGH University of Krakow, solo author Remigiusz Leśny) — upgrades that physical chassis into a self-contained autonomous ROS 2 Jazzy testbed backed by a declarative NixOS ground station.

---

## 1. Hardware Upgrade: From RF Vehicle to Autonomous Testbed

Because the B.Sc. chassis already separated the high-current 15.2 V propulsion rail from a regulated 5 V logic rail and reserved mounting space above the central bay, promoting the vehicle to onboard autonomy required mechanical adaptation rather than a full redesign:

- **Upper-deck perception mount:** A top mounting plate was added above the central body to carry the Raspberry Pi 5 and the ATmega328P real-time transceiver controller. The 2D DToF LiDAR sits elevated at $z \approx 17\text{ cm}$ above ground for an unobstructed $360^\circ$ scan plane.
- **IMU isolation:** The Adafruit BNO085 breakout is rigidly bolted along the chassis centerline, away from the electromagnetic field of the 911 W brushless traction motor.
- **Steering actuator upgrade:** Early closed-loop tests exposed steering lag and straight-line snaking under front-wheel load with the original TowerPro SG-5010 servo. Replacing it with a faster metal-gear digital servo (Miuzei 25 kg) eliminated mechanical phase lag from the steering loop.
- **ATmega328P board swap for direct USB-UART:** The B.Sc. Arduino Pro Mini was swapped for a pin-compatible Arduino Nano (same ATmega328P, 16 MHz, 5 V logic) whose integrated FTDI USB-UART converter (`0403:6001`) allows both 115200 bps command streaming and in-place firmware flashing directly from the Raspberry Pi 5.

![Assembled autonomous 1:10 RC platform with Raspberry Pi 5, LiDAR D300/LD19, BNO085 IMU, AVR controller, and handheld RC transmitter](../assets/msc/platform-real-world.jpg)

### Hardware Bill of Materials & Interfaces

| Subsystem | Hardware Model | Key Parameters & Role |
| :--- | :--- | :--- |
| **Onboard Compute (SBC)** | Raspberry Pi 5 (8 GB RAM) | BCM2712 (4× ARM Cortex-A76 @ 2.4 GHz), Ubuntu 24.04 LTS ARM64, ROS 2 Jazzy |
| **2D LiDAR** | D300 / LD19 (DToF) | $360^\circ$, 455 pts/rev, 10 Hz, 0.03–15 m range, CP2102 USB-UART @ 230400 bps (`/dev/ldlidar`) |
| **IMU** | Adafruit BNO085 | 9-DoF MEMS + CEVA SH-2 coprocessor, I2C 3.3 V (`/dev/i2c-1`, `0x4A`), 50 Hz (`GAME_ROTATION_VECTOR`) |
| **Real-Time Transceiver MCU** | ATmega328P (Arduino Nano, 16 MHz) | USB-UART FTDI (`0403:6001`, `/dev/arduino_rc`, 115200 bps), Timer1 PWM (`D2`/`D3`), 500 ms watchdog |
| **RF Fail-Safe Radio** | NRF24L01+ PA/LNA | 2.4 GHz ISM, 250 kbps, SPI (`D9`/`D10`), pipe `0x421DEF2137LL`, `AUX1` hardware `MANUAL/AUTO` |
| **Motor Controller (ESC)** | Hobbywing QuicRun WP 10BL120 G2 | 120 A continuous (760 A peak), 2–4S LiPo, integrated BEC powering the steering servo |
| **Traction Motor & Drive** | RC D3548 BLDC (911 W) | 3D-printed 5:1 herringbone gear reduction + Rzeppa CV half-shafts, **no wheel encoders** |
| **Steering Servo** | Miuzei 25 kg Digital | Metal gears, 50 Hz PWM (`1150–1850 µs`), powered by ESC BEC (upgraded from SG-5010) |
| **Power System** | 2× DXF LiPo 4S1P (parallel) | 15.2 V nominal, 6500 mAh / pack (140C) + 15.2 V → 5 V DC-DC step-down for SBC & MCU |

### Critical Electrical & Bus Integration Details

Three low-level integration details prevented hardware damage and non-deterministic boot failures:

1. **Deterministic USB-UART `udev` aliases:** Both the LiDAR CP2102 bridge and the ATmega328P FTDI/CH340 bridge enumerate as `/dev/ttyUSB*`. Relying on kernel enumeration order causes random port swaps across reboots. Persistent `udev` rules bind the LiDAR to `/dev/ldlidar` (230400 bps) and the AVR controller to `/dev/arduino_rc` (115200 bps, defined in [`99-arduino-rc.rules`](../src/ros2_ws/src/rc_autonomy/config/99-arduino-rc.rules) for both FTDI `0403:6001` and WCH CH340 `1a86:7523`).
2. **Strict 3.3 V I2C rail for Adafruit BNO085:** The breakout's onboard level shifter and 10 kΩ pull-up resistors on `SDA`/`SCL` reference `VIN`. Because Raspberry Pi 5's RP1 GPIO header is strictly 3.3 V tolerant, `VIN` must connect to Pin 1 (`3.3V`) — never `5V`.

| BNO085 Pin | Raspberry Pi 5 Physical Pin | RPi 5 Function | Notes |
| :---: | :---: | :---: | :--- |
| `VIN` | Pin 1 (or 17) | `3.3V` | Logic and pull-up reference (3.3 V only) |
| `GND` | Pin 6 (or 9) | `GND` | Common ground |
| `SDA` | Pin 3 | `GPIO 2 (SDA1)` | `/dev/i2c-1` data |
| `SCL` | Pin 5 | `GPIO 3 (SCL1)` | `/dev/i2c-1` clock |

3. **I2C 400 kHz configuration for SH-2 clock stretching:** The BNO085's SH-2 coprocessor uses I2C clock stretching during SHTP packet transfers. Setting `dtparam=i2c_arm_baudrate=400000` in `/boot/firmware/config.txt` (per Adafruit's Raspberry Pi guidance) allowed the Raspberry Pi 5 RP1 I2C controller to stream 50 Hz packets without frame drops, confirmed on bus address `0x4A` via `i2cdetect -y 1`.

---

## 2. Hard Real-Time AVR Transceiver Firmware & Hardware Fail-Safe

Actuation and safety arbitration are intentionally decoupled from Linux. The Raspberry Pi 5 runs perception, SLAM, and planning; the ATmega328P / AVR real-time transceiver controller runs [`receiver_autonomy.ino`](../src/firmware/receiver_autonomy/receiver_autonomy.ino) (`5,754 B` Flash, `298 B` RAM, compiled and flashed straight from the Raspberry Pi 5 via `arduino-cli`) and owns the physical PWM lines (`D2` ESC, `D3` steering servo via 16-bit `Timer1`).

Key firmware mechanisms:
- **Hardware `MANUAL / AUTO` override:** When the NRF24L01+ radio link (`250 kbps`, `AutoAck=false`, pipe `0x421DEF2137LL` — fixing a pipe address mismatch from Phase 1) is active, the transmitter's `AUX1` (`ch5`) switch arbitrates mode in hardware. `AUX1 = 0` (`MANUAL`) routes joystick channels straight to `Timer1` PWM and ignores the Raspberry Pi 5 completely. `AUX1 = 1` (`AUTO`) enables the UART command stream. For bench testing without the handheld transmitter powered on, `ALLOW_AUTONOMOUS_WITHOUT_RADIO` allows UART-only control while keeping the UART watchdog active.
- **Dual 500 ms watchdogs:** Both `RADIO_TIMEOUT_MS` and `UART_TIMEOUT_MS` are set to `500 ms`. If ROS 2 crashes, hangs, or the USB cable disconnects in `AUTO` mode, the controller immediately drops both PWM channels to neutral (`1500 µs`) and switches `D13` from solid ON to a slow warning blink.
- **Hobbywing ESC deadband compensation:** Bench characterization of the 4S-powered Hobbywing QuicRun WP 10BL120 G2 revealed a wide neutral deadband starting around `~1560 µs` forward and `~1440 µs` reverse. Linear mapping from `1500 µs` caused delayed, jerky launches indoors. The firmware applies piecewise-linear deadband compensation (`mapSpeedToEscPwm()`):
  - Forward (`v > 0.02 m/s`): mapped linearly across `1554–1610 µs` (gentle indoor cap).
  - Reverse (`v < -0.02 m/s`): mapped linearly across `1446–1390 µs`.
  - Neutral (`|v| <= 0.02 m/s`): hard `1500 µs` stop.
  - Steering (`±0.50 rad`): mapped to `1150–1850 µs`.

---

## 3. Declarative NixOS Ground Station & Unicast ROS 2 Networking

The development workstation runs **NixOS** and performs three roles: (1) remote code deployment over SSH/`rsync`, (2) Gazebo Harmonic simulation and regression benchmarking with NVIDIA GPU acceleration before physical runs, and (3) live `RViz2` visualization, keyboard teleop, and CSV telemetry collection.

To keep the host OS declarative while maintaining exact binary parity with Ubuntu 24.04 + ROS 2 Jazzy on the Raspberry Pi 5, the workstation runs a rootless Podman **Distrobox** container built from `docker.io/osrf/ros:jazzy-desktop` with NVIDIA Container Toolkit passthrough, defined in a single NixOS module ([`src/workstation/nixos/ros2-rpi.nix`](../src/workstation/nixos/ros2-rpi.nix)):

```nix
{ pkgs, ... }:
{
  services.avahi = { enable = true; nssmdns4 = true; };
  networking.hosts = { "192.168.1.106" = [ "rpi5" ]; };

  # Allow ROS 2 DDS traffic on the wired LAN interface
  networking.firewall.trustedInterfaces = [ "enp3s0" ];

  # Rootless Podman + NVIDIA Container Toolkit for Gazebo Harmonic & RViz2
  virtualisation.containers.enable = true;
  virtualisation.podman = {
    enable = true;
    defaultNetwork.settings.dns_enabled = true;
  };
  hardware.nvidia-container-toolkit.enable = true;

  users.users.rem = {
    subUidRanges = [ { startUid = 100000; count = 65536; } ];
    subGidRanges = [ { startGid = 100000; count = 65536; } ];
  };

  environment.systemPackages = with pkgs; [
    distrobox rsync rpi-imager tigervnc remmina
  ];
}
```

### Concrete NixOS & Networking Problems Solved

1. **Docker/Podman coexistence:** `dockerCompat` was left disabled in Podman so the rootless container stack did not collide with an existing Docker daemon on the workstation.
2. **Rootless `newuidmap` (`O_NOFOLLOW`) error:** `newuidmap` rejects symlinked `/etc/subuid` and `/etc/subgid` files. Declaring `subUidRanges` and `subGidRanges` directly on `users.users.rem` prompted NixOS to materialize regular mapping files, followed by `podman system migrate`.
3. **NVIDIA OpenGL 4.5 inside Distrobox:** Creating the container with `distrobox create --name ros2 --image docker.io/osrf/ros:jazzy-desktop --nvidia` (without duplicating Distrobox's default `--network=host`) exposed full OpenGL 4.5 / GLSL 4.5 acceleration to both Gazebo Harmonic and `RViz2`.
4. **Solving ZTE router UDP multicast blocking:** The workstation connects via wired Gigabit Ethernet (`enp3s0`, `192.168.1.109`) while the Raspberry Pi 5 connects over 5 GHz Wi-Fi (`192.168.1.106`) through a ZTE home router (`192.168.1.1`). The router silently drops UDP multicast packets between Ethernet and Wi-Fi clients — breaking both mDNS (`.local`) and default ROS 2 DDS discovery. The fix uses static `/etc/hosts` plus ROS 2 Jazzy's native unicast peer discovery:
   - `ROS_DOMAIN_ID=42` on both hosts
   - `ROS_STATIC_PEERS=192.168.1.106` on NixOS and `ROS_STATIC_PEERS=192.168.1.109` on Raspberry Pi 5
   - Verified with 504 B RTPS unicast packets on UDP port `17910` and live `RViz2` rendering.

### Headless Raspberry Pi 5 Optimization

On the vehicle side, Ubuntu 24.04 ARM64 was stripped down for headless robotics use:
- Key-only Ed25519 SSH access and `ufw` rules permitting port 22 and LAN traffic (`192.168.1.0/24`).
- Disabled GNOME GDM3 autologin (`AutomaticLoginEnable=false`) in favor of an on-demand TigerVNC + XFCE session (port `5902`). This cut idle RAM usage from `~2.3 GB` down to **`1.3 GB`** (`83.3%` free RAM, `0 B` swap, `46.9 °C` idle SoC temperature).

---

## 4. End-to-End 7-Node C++17 ROS 2 Architecture & Onboard Footprint

Every custom node in [`src/ros2_ws/src/rc_autonomy/`](../src/ros2_ws/src/rc_autonomy/) is written in native **C++17** (`rclcpp` + `Eigen3`, `ament_cmake`) so execution timing is directly comparable against the native C++ ROS 2 Nav2 stack without Python interpreter overhead.

![End-to-end distributed ROS 2 architecture spanning track sensors, NixOS ground station, Raspberry Pi 5 stack, and AVR actuation layer](../assets/msc/arch-end-to-end.png)

### Safety Arbitration (`twist_mux_node`) & Serial Bridge (`serial_bridge_node`)

Two dedicated C++17 nodes guard the boundary between high-level autonomy and physical actuation:

- **[`twist_mux_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/twist_mux_node.cpp) (20 Hz):** Deterministic priority arbiter merging velocity commands into `/cmd_vel` and publishing `/active_cmd_source`:
  $$\text{E-Stop (100)} \;>\; \text{Keyboard Teleop (50)} \;>\; \text{Autonomous Navigation (10)} \;>\; \text{IDLE (0)}$$
  Stale teleop or navigation streams expire after `0.5 s`. Hardware testing verified all 5 state transitions (`NAV → TELEOP → ESTOP → IDLE`) with takeover latency `< 50 ms` at `4.6%` of one CPU core.
- **[`serial_bridge_node.cpp`](../src/ros2_ws/src/rc_autonomy/src/serial_bridge_node.cpp) (20 Hz):** Converts `/cmd_vel` $(v, \omega)$ into front steering angle via bicycle Ackermann kinematics ($L = 0.26\text{ m}$):
  $$\delta = \arctan\!\left(\frac{\omega \cdot L}{v}\right) \quad \text{for } |v| > 0.05\text{ m/s}$$
  (allowing stationary steering checks when $|v| \le 0.05\text{ m/s}$). Frames are transmitted as ASCII `<v,delta>\n` over `/dev/arduino_rc` at 115200 bps (`4.3%` of one CPU core). On node shutdown, the destructor writes `<0.000,0.000>\n` and calls `tcdrain()` before closing the descriptor; if no board is attached, the node falls back to dry-run telemetry on `/serial_bridge/tx_frame` and retries every `2 s`.

### Measured Onboard Resource Footprint (Raspberry Pi 5)

The full 7-node C++17 stack (5 perception/SLAM nodes running under `rc-slam.service` plus `twist_mux_node` and `serial_bridge_node` under `rc-control.service`) was profiled directly on the Raspberry Pi 5:

| ROS 2 C++17 Process | Single-Core CPU | RAM | Role & Verified Rate |
| :--- | :---: | :---: | :--- |
| `bno085_imu_node` | 5.7% | 31.5 MB | Native SH-2 I2C driver → `/imu/data` (`50.03 Hz`, $\sigma = 1.21\text{ ms}$) |
| `component_container` (LiDAR) | 3.8% | 36.4 MB | `ldlidar::LdLidarComponent` → `/ldlidar_node/scan` (`9.92 Hz`) |
| `rf2o_laser_odometry_node` | 3.7% | 36.4 MB | 2D laser odometry → `/odom_rf2o` (`10 Hz`) |
| `ekf_node` (`robot_localization`) | 5.7% | 40.1 MB | EKF fusion → `/odometry/filtered` + TF (`30 Hz`, $\sigma_x^2 = 0.0128\text{ m}^2$) |
| `async_slam_toolbox_node` | 4.5% | 55.2 MB | 2D occupancy mapping → `/map` (`0.03 m/px`, `1 Hz`) |
| **Perception + SLAM Subtotal (5 nodes)** | **23.4% (5.9% total)** | **199.6 MB** | Verified live room map: `195 × 116 px` (`5.85 × 3.48 m`) |
| `twist_mux_node` + `serial_bridge_node` | 8.9% (4.6% + 4.3%) | 63.8 MB | Priority arbitration + 115200 bps UART bridge (`20 Hz`) |
| **Full 7-Node Stack Total** | **32.3% (8.1% of 4 cores)** | **263.4 MB (3.3%)** | **SoC temp: 56.8–57.3 °C** (`>22 °C` below 80 °C throttle limit) |

---

With hardware interfaces locked down, dual-watchdog fail-safes verified, and over 91% of the Raspberry Pi 5's compute capacity still free, the core challenge shifted from systems integration to robotics algorithms: how to localize accurately without wheel encoders and how to plan and track smooth, kinematically valid Ackermann trajectories — including reversing out of dead-end traps.

**Next:** [Chapter 3 — Encoderless Perception, Algorithm Selection & Trajectory Planning →](./03-perception-and-navigation-algorithms.md)
