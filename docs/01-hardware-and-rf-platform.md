[README](../README.md) | [Chapter 2: System Architecture & NixOS →](./02-system-architecture-and-nixos.md)

# Chapter 1: Hardware, Mechanics & Custom RF Platform (Phase 1 — B.Sc. Foundation)

> **Context:** B.Sc. Engineering Thesis — *"Radio-Controlled Car Model"* (AGH University of Krakow, Faculty of Computer Science, supervised by dr inż. Jacek Stępień, co-authored with Michał Glos).
>
> **Division of Ownership:** Michał Glos led the 3D mechanical CAD modeling and vehicle wiring integration; Remigiusz Leśny designed the handheld transmitter schematic, assembled and soldered the transmitter electronics, developed the embedded transmitter/receiver firmware (with Michał's assistance), and assisted with full-vehicle mechanical assembly.

Most autonomous robotics projects begin by purchasing a commercial off-the-shelf (COTS) RC chassis and bolting sensors on top. That approach hides mechanical tolerances, power distribution constraints, and radio-link failure modes behind black-box hardware.

In Phase 1, we built the entire 1:10 Ackermann vehicle, power bus, 2.4 GHz handheld transmitter, onboard receiver, and AVR firmware from scratch. Crucially, the chassis and electrical architecture were never designed as a closed RC toy: from the initial CAD sketches, we reserved mechanical mounting, regulated 5 V power, and UART wiring for an onboard **Raspberry Pi 5** and **2D LiDAR**, turning the B.Sc. hardware platform directly into the physical testbed for Phase 2 (M.Sc. autonomous perception and navigation).

![Finished 1:10 Ackermann RC vehicle front view](../assets/bsc/vehicle-front.jpg)

---

## 1. Mechanical Design & 3D Printing

The vehicle was modeled in **Autodesk Fusion 360** at 1:10 scale with Formula 1-inspired packaging and printed in **PLA**. Because FDM-printed parts experience wear and impact loads during testing, the primary structural requirement was **modularity**: any damaged subsystem had to be replaceable without reprinting or scrapping the rest of the car.

| Full Vehicle CAD — Front Isometric | Full Vehicle CAD — Rear Isometric |
| :---: | :---: |
| ![Full 1:10 vehicle front CAD render](../assets/bsc/vehicle-complete.png) | ![Full 1:10 vehicle rear CAD render](../assets/bsc/vehicle-complete-rear.png) |

### 1.1 Three-Segment Threaded-Rod Chassis

Rather than printing a monolithic tub, the structure splits into **three independent segments** — front (steering and front suspension), central (batteries, electronics, and compute deck), and rear (motor, 5:1 reduction gearbox, and rear suspension):

- **Structural Spine:** Four **3 mm steel threaded rods** screw into the rear segment, run through full-length bores in the central chassis, and pass through the front segment. Four locknuts at the nose clamp the entire assembly under axial compression.
- **Central Bay Layout:** The central segment houses three longitudinal compartments: two outer bays for the parallel 4S LiPo packs and a protected center tunnel for wiring harnesses and the RF receiver. Three cutouts per side wall serve both as cable pass-throughs (allowing arbitrary battery lead orientation) and as weight-reduction pockets. A front slot routes the steering servo harness, while a dedicated rear pocket seats the 120 A ESC.
- **Quick-Access Compute Deck:** A dedicated 3D-printed mounting bracket bolts to the central chassis via **four angled screws** rather than top-down fasteners. Because the Raspberry Pi 5 enclosure mounts on top of this bracket, angled perimeter fasteners let us unbolt and lift the entire Raspberry Pi 5 + case assembly as a single unit to service the receiver and wiring harness underneath without disassembling the SBC case.

| Central Modular Chassis CAD | Raspberry Pi 5 Quick-Access Mount CAD |
| :---: | :---: |
| ![Central modular chassis segment CAD](../assets/bsc/chassis-cad.png) | ![Raspberry Pi 5 chassis mount CAD](../assets/bsc/rpi-holder-cad.png) |

### 1.2 Drivetrain: 5:1 Herringbone Gearbox & Rzeppa CV Joints

Delivering 911 W of brushless power into an independent-suspension rear axle posed two mechanical design problems: selecting a durable, compact gear reduction and transmitting torque smoothly across changing suspension angles.

#### 5:1 Double-Helical (Herringbone) Reduction

The gearbox pairs a **10-tooth pinion** (bolted directly to the D3548 motor rotor via three M3 screws) with a **50-tooth main gear**, giving a **5:1 reduction ratio**. That ratio was bounded from both sides: the 50T gear had to clear the vertical height of the rear gearbox housing aligned with the central chassis, while the 10T pinion had to fit the motor shaft and bolt pattern without sacrificing tooth strength at high RPM.

We selected **double-helical (herringbone) teeth** instead of straight spur gears:

| Property | Double-Helical (Herringbone) Gears | Straight Spur Gears |
| :--- | :--- | :--- |
| **Tooth engagement** | Continuous progressive contact; smoother, quieter at high RPM | Discrete impact per tooth; louder whine |
| **Axial alignment** | Self-centering (opposing helix angles cancel axial thrust) | Requires external axial retention |
| **Load distribution** | Spread across multiple angled teeth simultaneously | Concentrated along a single straight contact line |
| **Trade-offs** | Harder to model and print cleanly; wider profile; higher sliding friction | Compact and easy to print; lower friction |

| Rear 5:1 Herringbone Drivetrain CAD | Gear Mesh Top View |
| :---: | :---: |
| ![Rear 5:1 herringbone drivetrain CAD](../assets/bsc/drivetrain-cad.png) | ![Drivetrain gear train top view](../assets/bsc/drivetrain-gears-top.png) |

#### Constant-Velocity Driveshafts: Rzeppa vs. Cardan Joints

A rigid straight axle cannot articulate with independent coilover suspension. Our initial articulated concept used a **Cardan (universal) joint**, which is mechanically simple to print. However, a single Cardan joint is **asynchronous**: whenever the input and output shafts operate at a non-zero angle, the driven shaft suffers periodic angular-velocity pulsations twice per revolution, inducing drivetrain vibration and uneven wheel torque under suspension compression.

To maintain constant angular velocity ($\omega_{\text{out}} = \omega_{\text{in}}$) across articulation angles, we implemented custom **Rzeppa constant-velocity (CV) joints** on both ends of each rear half-shaft (one at the gearbox output, one at the wheel hub, joined by a central dogbone shaft):

- Standard automotive Rzeppa joints use six steel balls held in the homokinetic bisector plane by an internal cage. To keep wall thicknesses printable on a desktop FDM printer and simplify assembly, we designed a **4-ball Rzeppa geometry** using **4 mm hardened steel bearing balls** and a printed cage.
- All rotating shafts are supported by **XiKe 6802-2RS sealed ball bearings** (`15 × 24 × 5 mm`).

| Rzeppa CV Joint Principle | Exploded Driveshaft CAD | Printed Gear, Bearings & Shafts |
| :---: | :---: | :---: |
| ![Rzeppa constant-velocity joint diagram](../assets/bsc/rzeppa-joint.png) | ![Exploded dogbone driveshaft CAD assembly](../assets/bsc/driveshaft-assembly-cad.png) | ![Printed gear, bearings, axle shafts](../assets/bsc/driveshaft-photo.jpg) |

### 1.3 Ackermann Steering Geometry

When a four-wheeled vehicle turns, the inner front wheel travels along a tighter radius than the outer front wheel. Turning both front wheels by the same angle forces the tires to scrub laterally, accelerating wear and destabilizing cornering. **Ackermann geometry** aligns the perpendiculars of all four wheels onto a single Instantaneous Center of Rotation (ICR), satisfying:

$$\cot(\beta) - \cot(\alpha) = \frac{a}{L}$$

where $\alpha$ and $\beta$ are the inner and outer front steering angles, $a$ is the lateral distance between kingpin pivots, and $L$ is the wheelbase.

Packaging constraints inside the narrow nose prevented a single straight tie-rod, so we modeled a multi-link Ackermann linkage:
1. **Steering Pushrod:** Converts the rotary horn motion of the TowerPro SG-5010 servo into linear travel.
2. **Bellcrank Lever Assembly:** A chassis-mounted lever body pivots on a bolt and drives the left and right steering arms through multi-axis **ball joints**.
3. **Steering Knuckles:** Dual-purpose hubs connecting the steering linkage to the front double-wishbone suspension via a vertical kingpin bore and lateral tie-rod mount.

| Ackermann ICR Geometry | Steering Linkage — Front CAD | Steering Linkage — Rear CAD |
| :---: | :---: | :---: |
| ![Ackermann steering geometry ICR diagram](../assets/bsc/ackermann-geometry.png) | ![Front Ackermann steering linkage CAD](../assets/bsc/steering-front-cad.png) | ![Steering assembly rear view CAD](../assets/bsc/steering-rear-cad.png) |

### 1.4 Independent Suspension & Aerodynamics

Both axles run independent **double-wishbone suspension** with **KEEDA 4 RC 1:10 wheels and tires** (`26 × 65 × 65 mm`) and **INJORA 80 mm 1:10 oil/coilover shocks** (`1090046`):

- **Front Suspension:** Upper and lower wishbones bolt to the nose block using **heat-set M4 nuts** pressed into PLA at ~500 °C with a soldering iron. The knuckle carrier geometry includes physical travel stops to prevent bottoming out or over-extending the suspension. A 3-bolt front stabilizer/shock tower reduces body roll and provides multiple mounting holes to tune shock inclination angle across **two front shocks**.
- **Rear Suspension:** Uses the same double-wishbone architecture with hub carriers acting as travel limiters, but scales up to **four rear shocks** anchored between the upper wishbones and tall integrated slots in the rear gearbox housing. Moving the shock mounts to the upper arms freed lateral clearance around the Rzeppa driveshafts and handled the higher rear axle mass (BLDC motor, gearbox, ESC, and batteries).
- **Aerodynamics:** A front **splitter** routes airflow over the chassis nose to reduce drag, paired with a rear **spoiler** that generates downforce over the driven rear wheels at speed.

| Front Suspension & Steering CAD | Rear Suspension & 4-Shock Drivetrain CAD |
| :---: | :---: |
| ![Front suspension and steering CAD](../assets/bsc/suspension-front-cad.png) | ![Rear suspension and drivetrain CAD](../assets/bsc/suspension-rear-cad.png) |

| Front Splitter CAD | Rear Spoiler CAD |
| :---: | :---: |
| ![Front aerodynamic splitter CAD render](../assets/bsc/aero-splitter-cad.png) | ![Rear aerodynamic spoiler CAD render](../assets/bsc/aero-spoiler-cad.png) |

### 1.5 Assembly & Real-World Engineering Issues Solved

Building a functional 3D-printed drivetrain exposed practical FDM manufacturing issues that never show up in CAD:

| Assembled Front Segment | Assembled Rear Segment | Full Chassis Bench Assembly |
| :---: | :---: | :---: |
| ![Assembled 3D-printed front suspension segment](../assets/bsc/front-segment-photo.jpg) | ![Assembled 3D-printed rear drive segment](../assets/bsc/rear-segment-photo.jpg) | ![Assembled 3D-printed chassis bench photo](../assets/bsc/vehicle-assembled.jpg) |

1. **Zero-Tolerance Bearing Seats:** Bearing pockets were initially modeled at nominal `24 mm` OD with zero clearance for a press fit. Hand sanding was ineffective, rotary sanding drums left uneven bores, and thermal press-fitting risked warping the PLA. After validating structural survival on a sacrificial test print, we mechanically press-fitted the `6802-2RS` bearings using a hammer and drift punches without cracking a single part.
2. **Front Wheel Axial Wobble:** Mounting each front wheel on a single bearing amplified FDM layer tolerances into noticeable wheel play. We retrofitted each front knuckle with a **second `6802-2RS` bearing separated by a PTFE (Teflon) spacer washer**, reducing play to negligible levels.
3. **Zero-Tolerance Fastener Holes:** Modeling screw bores at nominal diameter for direct tapping into PLA caused slow assembly and excessive friction on rotating wishbone pivots, requiring manual reaming with oversized drill bits. **DFM takeaway:** always model explicit radial clearance (`+0.2–0.4 mm`) on pivoting FDM joints.
4. **BLDC Pinion Misalignment (~1.0–1.5 mm):** Cumulative print tolerances shifted the 10T pinion laterally relative to the 50T herringbone gear. Rather than reprinting the motor mount, we inserted **precision shim washers** between the motor face and the printed bracket. This simultaneously aligned the gear mesh and solved a secondary clearance issue where the available mounting bolts would otherwise have contacted the motor's stator windings.
5. **Shock Fitment & Spring Rate:** Switching to a more economical shock model changed the eyelet width, requiring a quick CAD revision and reprint of the mounts. Once assembled, the stock springs sagged under the full dual-LiPo + chassis payload and were replaced with stiffer springs.
6. **Cracked Steering Knuckle & Spinning Ball-Joint Spheres:** Tight tolerances fractured one steering knuckle at the tie-rod joint after its wheel and bearings were already press-fitted. We thermally welded the joint back together with a soldering iron and spare PLA filament, then stepped up drill diameters carefully to restore the bore. For the steering ball joints — where tapping an M4 screw caused the small captive sphere to spin — we downsized to **M3 through-bolts secured with locknuts** on the backside.

---

## 2. Power Distribution & Onboard Electronics Architecture

The electrical system separates **high-current traction power**, **medium-current steering actuation**, and **clean 5 V logic power** onto distinct rails sharing a common ground reference.

![Complete onboard vehicle wiring schematic](../assets/bsc/schematic-vehicle.png)

### 2.1 Onboard Vehicle Hardware BOM

| Subsystem | Component | Key Verified Specifications |
| :--- | :--- | :--- |
| **Energy Storage** | 2× DXF 4S LiPo (wired in parallel) | `4S1P`, `15.2 V` nominal (`3.2–4.3 V/cell`), `6500 mAh` each (`13000 mAh` combined), `140C` max discharge |
| **Traction Drive** | Hobbywing QuicRun WP 10BL120 G2 ESC | Brushless, `120 A` continuous / `760 A` peak, `2–4S LiPo`, switching BEC `6 V / 7.4 V @ 5 A`, PWM control |
| **Traction Motor** | RC D3548 BLDC Motor | `911 W` max power, `11.1–18.5 V` DC, `2150 g` max thrust rating, `35 × 48 mm`, `5 mm` shaft, `0–80 °C` |
| **Steering Actuator** | TowerPro SG-5010 Servo | `4.8–6.0 V`, `0°–180°` range, `6.5 kg·cm` (`0.637 N·m`) torque and `0.16 s / 60°` speed at `6.0 V` |
| **Logic Power Rail** | DC-DC Step-Down Buck Converter | `5–24 V` input → regulated `5 V` output (isolates logic from motor bus) |
| **RF Receiver MCU** | Arduino Pro Mini (ATmega328P) | `5 V`, `16 MHz`, 22 I/O pins, 6-pin FTDI USB-UART programming header |
| **Radio Transceiver** | NRF24L01+ PA + LNA (SMA antenna) | `2.4–2.5 GHz`, `+20 dB` PA, `+10 dB` LNA, SPI, `3.3 V` regulator adapter, up to `400–800 m` LOS range |
| **Phase 2 Compute (Pre-Wired)** | Raspberry Pi 5 (8 GB) | Broadcom BCM2712 quad-core Cortex-A76 @ `2.4 GHz`, 8 GB RAM, 40-pin GPIO, 2× USB 3.0 + 2× USB 2.0 |
| **Phase 2 Perception (Pre-Wired)** | 2D LiDAR D300 | `5 V` powered, UART `TX` → RPi5 `GPIO15 (UART_RXD)`, `RX` → RPi5 `GPIO14 (UART_TXD)` |

### 2.2 Power & Signal Routing Topology

1. **High-Current Traction Bus (`15.2 V`):** Both 4S LiPo packs feed the Hobbywing ESC in parallel, doubling capacity to `13000 mAh` and sharing peak discharge current across both packs. The ESC drives the D3548 BLDC motor over its three phases (`U`, `V`, `W`).
2. **Steering Actuator Rail (`6 V` BEC):** The TowerPro SG-5010 draws power directly from the ESC's built-in `6 V / 5 A` switching BEC rather than the logic buck converter, keeping heavy servo stall currents off the microcontroller and Raspberry Pi 5 rail. Its PWM control signal connects to **Receiver Channel 1 (`PWM1`)**.
3. **ESC Throttle Signal:** The ESC's PWM throttle input connects to **Receiver Channel 2 (`PWM2`)**.
4. **Regulated Logic Bus (`5 V`):** A dedicated `5–24 V → 5 V` step-down converter taps the `15.2 V` battery bus in parallel with the ESC and supplies `5 V` to the **Arduino Pro Mini receiver**, the **Raspberry Pi 5** (GPIO pin 2), and the **LiDAR D300** (`VCC`), all tied to a common ground.
5. **Pre-Wired Autonomy Interface:** Even during Phase 1 testing, the LiDAR D300 UART lines (`TX`↔`RX` cross-wired to RPi5 pins 8 and 10) and `5 V` power headers were already integrated into the vehicle schematic so Phase 2 could focus purely on autonomy software and dual-mode firmware.

---

## 3. Custom Handheld RF Transmitter & Onboard Receiver

Instead of buying an off-the-shelf pistol-grip radio, we engineered a custom 8-channel 2.4 GHz transmitter and matching perfboard receiver around ATmega328P microcontrollers and `NRF24L01+ PA + LNA` transceivers.

### 3.1 Handheld Pistol-Grip Transmitter

Because the 3D-printed pistol-grip shell offered minimal internal volume, the initial breadboard prototype could not fit inside the housing. We desoldered all header pins from an **Arduino Nano v3** (`ATmega328P`, `16 MHz`, `32 KB` Flash, `2 KB` SRAM, `1 KB` EEPROM) and point-to-point soldered every peripheral directly using color-coded harnesses, segmented female header blocks, and heat-shrink tubing. Heat-set `3 mm` threaded inserts secure the outer shell halves.

| Assembled Handheld RF Transmitter | Transmitter Electrical Schematic (KiCad) |
| :---: | :---: |
| ![Assembled custom handheld RF transmitter](../assets/bsc/transmitter-assembled.jpg) | ![Custom handheld RF transmitter schematic](../assets/bsc/schematic-transmitter.png) |

**Power & Ergonomic Controls:**
- **Battery & 5 V Boost Power Stage:** Two **Samsung INR18650** Li-Ion cells (`3.7 V` nominal, `3500 mAh`, `20 A` max discharge, `3.0–4.2 V`) wired in parallel (`7000 mAh @ 3.7 V`) sit inside the grip and feed a `5 V` boost/charge-discharge module (`U5`) switched by `SW1`. Because the internal module's SMD battery-level LEDs were hidden by the enclosure, we desoldered them and wired four `3 mm` external indicator LEDs through the rear base. A `10 kΩ` resistor (`R6`) routes the battery positive node to `A7` for firmware voltage monitoring.
- **Steering Wheel & Throttle Trigger:** Two PS2 analog joystick modules (`U2`, `U3`) provide primary proportional inputs on `A0` and `A1`. The rubber thumb caps were removed: the throttle joystick shaft receives a 3D-printed trigger, while the steering joystick shaft is shortened and coupled via a steel pin and printed linkage to the side-mounted steering wheel so wheel rotation translates cleanly into single-axis potentiometer movement.
- **Auxiliary Analog & Toggle Controls:** Two rotary potentiometers (`RV1`, `RV2` on `A2`, `A3`) drive Channels 3 and 4 (allowing instant fallback control if servo/ESC plugs are moved from receiver pins 1–2 to 3–4, or future speed/steering limiters). Two 3-position toggle switches (`SW2`, `SW3` on `D2`–`D5`) provide four digital auxiliary channels (`AUX1`–`AUX4`), each stabilized by a `10 kΩ` pull-down resistor (`R1`–`R4`) to prevent floating inputs and paired with four `1.5 mm` status LEDs (`D1`–`D4` via a `330 Ω` resistor).
- **Single-Pin Resistor-Ladder Trim Buttons:** Four tactile microswitches (`U6`–`U9`) adjust steering and throttle center trim. To conserve GPIO pins, all four buttons share a single analog input (`A6`) through a resistor voltage-divider ladder (`3.3 kΩ`, `2.2 kΩ`, `2 kΩ`, `1 kΩ`, `10 kΩ`).
- **Mode/Audio Button, OLED Telemetry & Buzzer:** Push-button `SW4` (`D6`) toggles linear vs. exponential response on short press and mutes/unmutes audio feedback on long press. A `128 × 64` **SSD1306 OLED** (`I2C` on `A4`/`A5`, ~20–30 mA) displays live throttle, steering, pot values, switch states, battery status, driving curve mode, and audio state. An active buzzer (`BZ1` on `D7`) provides `50 ms` audio clicks and low-battery warnings.
- **Serviceability & Noise Reduction:** A flexible transparent cap in the top cover lets the operator view the MCU status LED and press `RESET` without opening the shell. To suppress RF/digital noise on the SPI bus, the `MOSI` and `MISO` lines between the Nano and the `NRF24L01+` breakout (fed by its dedicated `3.3 V` regulator adapter) were tightly twisted around a `GND` wire.

### 3.2 Onboard 8-Channel Receiver

The vehicle-side receiver was soldered onto a compact perfboard around an **Arduino Pro Mini** (`ATmega328P`, `5 V`, `16 MHz`) and a matching **NRF24L01+ PA + LNA** module:

![ATmega328P RF receiver electrical schematic](../assets/bsc/schematic-receiver.png)

- **Standardized 3-Row Output Bank:** Three 8-pin male header strips (`Signal`, `5 V`, `GND`) expose **4 hardware/timer PWM channels** (`D2`–`D5`, labeled Channels 1–4) and **4 digital auxiliary outputs** (`D6`, `D7`, `D8`, `A0`, labeled Channels 5–8) compatible with standard 3-pin RC servo/ESC connectors.
- **External Power & Flashing Headers:** A 3-pin power header (`5 V`, `GND`, `VIN 7–12 V`) accepts regulated `5 V` from the onboard buck converter, and a 6-pin female **FTDI header** (`TXO`, `RXI`, `VCC`, `GND`) enables in-chassis firmware updates via a USB-to-TTL serial adapter.

---

## 4. Embedded Firmware & Communication Protocols

Both microcontrollers were programmed in C++ (Arduino IDE) using `SPI.h`, `nRF24L01.h`, `RF24.h`, plus `Wire.h`, `Adafruit_GFX.h`, `Adafruit_SSD1306.h`, and `EEPROM.h` on the transmitter and `Servo.h` on the receiver.

### 4.1 Radio Link & Hardware Bus Specification

| Interface / Parameter | Specification | Engineering Rationale |
| :--- | :--- | :--- |
| **RF Transceiver Bus** | SPI (`D13` SCK, `D12` MISO, `D11` MOSI, `D10` CSN, `D9` CE) | Hardware SPI on ATmega328P; twisted `MOSI`/`MISO` around `GND` on TX |
| **Pipe Address** | `0xE8E8F0F0E1LL` (`uint64_t`, 40-bit fixed pipe) | Deterministic pairing between `pipeOut` (TX) and `pipeIn` (RX) |
| **RF Data Rate** | `RF24_250KBPS` (250 kbps) | Maximizes receiver sensitivity and link margin over 1 Mbps / 2 Mbps modes |
| **Auto-Acknowledge** | `radio.setAutoAck(false)` | Eliminates ACK/retry stalls in a real-time control loop; fresh packets supersede drops |
| **Payload Format** | 8-byte binary struct (`MyData` / `Received_data`) | Compact single-frame transfer (`4×` analog channels `0–255` + `4×` digital AUX channels) |
| **OLED Display Bus** | I2C (`A4` SDA, `A5` SCL), `128 × 64` SSD1306 | Live status UI with compile-time `#if` display-height check |
| **Trim Persistence** | On-chip ATmega328P EEPROM (`1 KB`) | Retains steering and throttle zero-point trim across power cycles |
| **Link-Loss Failsafe** | `1000 ms` RX timeout (`millis() - lastRecvTime > 1000`) | Invokes `reset_the_Data()` to neutralize throttle & steering on signal loss |

### 4.2 Binary Packet Structure

Both ends share an identical 8-byte packed channel layout transmitted over `0xE8E8F0F0E1LL`:

```cpp
const uint64_t pipeOut = 0xE8E8F0F0E1LL; // pipeIn on receiver
RF24 radio(9, 10);                       // CE = D9, CSN = D10

struct MyData {
  byte throttle; // Ch1/Ch2 analog (0-255)
  byte steer;
  byte pot1;     // Rotary pot RV1 (0-255)
  byte pot2;     // Rotary pot RV2 (0-255)
  byte AUX1;     // SW2 position 1
  byte AUX2;     // SW2 position 2
  byte AUX3;     // SW3 position 1
  byte AUX4;     // SW3 position 2
};
```

### 4.3 Stick Response Curves & EEPROM Trim Logic

At each iteration of the transmitter's main loop:
1. **Battery & Button Polling:** Reads battery voltage (`A7`) and decodes the resistor ladder (`A6`). Windowed ADC thresholds identify which trim switch was pressed — for example, `430 < button_read < 500` increments `steer_fine`, while `320 < button_read < 380` decrements it. Edge-latch booleans (`steer_decrease`, `steer_increase`) ensure one press adjusts trim by exactly one step.
2. **EEPROM Persistence & Audio Feedback:** Every trim adjustment writes immediately to non-volatile memory (`EEPROM.write(2, steer_fine)`) and, if audio is enabled, drives the buzzer high for `50 ms`.
3. **Linear vs. Exponential Mapping:** Depending on the active driving mode toggled by `SW4`, raw 10-bit ADC readings (`0–1023`) pass through either:
   - `map_normal(raw, 0, 512, 1023, inverted)` — linear 1:1 stick mapping, or
   - `map_exponential(raw, inverted)` — flattened slope near neutral for fine low-speed throttle modulation and straight-line steering precision while retaining full authority at stick endpoints.
4. **Trim Offset, Clamping & Transmission:** Stored trim offsets (`throttle_fine - 127`, `steer_fine - 127`, `pot1_fine - 111`, `pot2_fine - 166`) are applied, clamped via `constrain(..., 0, 255)`, packed alongside `AUX1`–`AUX4`, transmitted with `radio.write(&data, sizeof(MyData))`, and rendered onto the SSD1306 OLED.

### 4.4 Receiver PWM Output & 1000 ms Failsafe Watchdog

On startup, the receiver attaches four `Servo` instances (`channel_1` through `channel_4`) to its PWM output pins, calls `reset_the_Data()` to initialize safe neutral defaults, and configures the radio:

```cpp
radio.begin();
radio.setAutoAck(false);
radio.setDataRate(RF24_250KBPS);
radio.openReadingPipe(1, pipeIn);
radio.startListening();
```

During each loop cycle, `receive_the_data()` drains all pending radio packets and updates the link timestamp:

```cpp
void receive_the_data() {
  while (radio.available()) {
    radio.read(&received_data, sizeof(Received_data));
    lastRecvTime = millis();
  }
}
```

If `millis() - lastRecvTime > 1000`, the receiver assumes RF link loss (out-of-range driving or dead transmitter battery) and immediately calls `reset_the_Data()` to drive throttle and steering back to safe neutral PWM pulses before updating the `Servo` outputs and digital `AUX` pins.

### 4.5 Bench Verification & Finished Platform

Before full-vehicle driving tests, the handheld transmitter was verified by flashing firmware over a USB-to-TTL serial adapter and validating every control input live on the SSD1306 OLED: `linear ↔ exponential` mode switching, rotary potentiometer sweeps, steering wheel linkage linearity, and throttle trigger range. Subsequent full-vehicle tests confirmed responsive proportional steering, smooth BLDC acceleration through the 5:1 herringbone + Rzeppa drivetrain, and reliable neutral recovery when powering off the transmitter.

| Completed Vehicle — Front View | Completed Vehicle — Rear View |
| :---: | :---: |
| ![Finished physical vehicle front photo](../assets/bsc/vehicle-front.jpg) | ![Finished physical vehicle rear photo](../assets/bsc/vehicle-rear.jpg) |

---

## 5. Bridge to Phase 2: From Radio-Controlled Chassis to Autonomous ROS 2 Platform

Finishing Phase 1 delivered more than a working RC car — it produced a field-tested, serviceable robotics platform with every mechanical and electrical hook required for autonomy already in place:

- **Zero Chassis Redesign Required:** The quick-release angled-screw deck over the central bay already carried the **Raspberry Pi 5** enclosure, while the rear and upper structure supported the **2D LiDAR** without interfering with suspension travel or battery swaps.
- **Dual-Rail Power Budget Ready for Compute:** With `13000 mAh` across parallel 4S LiPo packs and an isolated `15.2 V → 5 V` step-down regulator already feeding the logic rail, adding an active Raspberry Pi 5 + LiDAR + IMU payload required no overhaul of the traction power tree.
- **Upgradeable Safety Boundary:** Because we owned the ATmega328P receiver architecture and firmware completely, transitioning to autonomous control in Phase 2 did not require ripping out the RC radio. Instead, the Phase 1 Arduino Pro Mini was swapped for a pin-compatible **Arduino Nano** (the same ATmega328P MCU, adding an integrated FTDI USB-UART interface for direct Raspberry Pi 5 streaming) and upgraded in firmware into a **dual-mode RF + UART safety transceiver** — keeping the custom handheld transmitter as a hardware `MANUAL/AUTO` override switch and tightening the autonomy command watchdog from `1000 ms` down to `500 ms`.

Once the physical vehicle, power distribution, and wireless control loop were reliable, the next engineering challenge was building the onboard ROS 2 perception stack, dual-mode AVR safety bridge, and a reproducible NixOS ground-station workflow.

**Next Chapter:** [Chapter 2 — Autonomous System Architecture & NixOS Ground Station](./02-system-architecture-and-nixos.md)
