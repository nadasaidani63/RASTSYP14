# Building the LivingMap prototype: step-by-step implementation guide

This guide turns the repository into the working prototype: two robots (Writer and Executor),
five LoRa beacons, a gateway at the arena entrance and a command post. Follow the steps in order:
each one ends with a check, so a problem is found where it appears.

The same software runs in simulation and on the robots. The decision-making code (Writer
exploration, beacon policy, Executor planning, gateway, command post) is shared. Only the
layer that touches the world changes:

| Function | In simulation | On the prototype |
|---|---|---|
| Robot motion and odometry | Gazebo physics | `base_driver` (L298N + optical encoders, + gyro on the Executor) |
| Range scanning | Gazebo LiDAR | Writer: LD06 LiDAR · Executor: ToF scanner (3 × VL53L0X on a servo, on its own ESP32), turned into the same `/executor/scan` |
| Front safety | — | HC-SR04 ultrasonic on each robot: forward motion stops near an obstacle |
| Event detection (victim, gas, fire, blocked path) | event zones in `config/events.yaml` | `event_fusion`: MQ2 gas, DHT22 heat (fire), LiDAR (blocked path); victims with the Pi Camera and YOLO on the Writer's Pi (`victim_camera`) |
| Beacon drop | instantaneous | placed by hand where the Writer asks, then written by LoRa and confirmed by the beacon (`lora_bridge`) |
| Radio mesh | `living_map_radio` model | real LoRa beacons + `lora_bridge` on every machine |
| Gateway ↔ command post link | `living_map_link_sim` | `living_map_uplink` (TCP, store and forward) |
| Executor localization | shared simulated odometry | AMCL in the Writer's map |

```
            INSIDE     (ROS_DOMAIN_ID=42, Wi-Fi only at the entrance)          OUTSIDE (ROS_DOMAIN_ID=43)
 ┌──────────── Writer (Pi 4) ──────────┐                                ┌──── Command-post laptop ────┐
 │ SLAM Toolbox · Nav2 · writer ·       │                                │ command_post + dashboard    │
 │ frontier explorer · beacon_manager   │     ┌── Gateway laptop ──┐     │   http://localhost:8081     │
 │ event_fusion · lora_bridge ·         │     │ gateway            │     │ command_post_uplink         │
 │ base_driver                          │     │ lora_bridge        │◄────┤   (TCP server)              │
 │ serial_hub ─UART─ ESP32 ─ Ra-02 LoRa │~LoRa│ serial_hub ─USB─   │ TCP └─────────────────────────────┘
 │   LD06 · HC-SR04 · 2 encoders ·      │ mesh│   LoRa dongle      │  (the gateway and the command post
 │   MQ2 · DHT22                        │ via │   + NEO-6M GPS     │   can be the same laptop)
 └──────────────────────────────────────┘ beacons gateway_uplink   │
 ┌──────────── Executor (Pi 4) ─────────┐   ▲  └────────────────────┘
 │ AMCL in the Writer's map · Nav2 ·    │   │  ADVERT / WRITE / RESOLVE (34 bytes)
 │ executor (+ SUSPECT check)           │~~~┘  + robot telemetry and gateway heartbeat
 │ lora_bridge · base_driver            │      (ADVERT frames with reserved IDs ≥ 0xFF00)
 │ serial_hub ─UART─ ESP32 ─ Ra-02 LoRa │
 │   MPU6050 · HC-SR04 · 2 encoders ·   │
 │   UART2 ◄─ scanner ESP32 (3 VL53L0X  │
 │            on a servo)               │
 └──────────────────────────────────────┘
```

---

## Step 0. What you need

### Parts list

| Part | Qty | Where it goes |
|---|---:|---|
| Raspberry Pi 4 Model B + 32 GB micro-SD card | 2 | one per robot |
| ESP32 DevKit | 9 | 2 robots + 1 Executor scanner + 5 beacons + 1 gateway dongle |
| LoRa Ra-02 (433 MHz) + antenna | 8 | 2 robots + 5 beacons + 1 gateway dongle |
| DC motor | 4 | 2 per robot (left, right) |
| Optical fork encoder (IR slot + LM393) | 4 | one per motor |
| L298N dual H-bridge | 4 | 1 per robot (the other 2 are spares) |
| LiDAR (LD06 / LD19) | 1 | Writer |
| Time-of-flight sensor (VL53L0X) | 3 | Executor scanner |
| Servo motor (SG90 / MG90) | 1 | Executor scanner (turns the 3 ToF sensors) |
| MPU-6050 | 1 | Executor |
| HC-SR04 ultrasonic | 2 | one per robot (front) |
| MQ2 gas sensor | 1 | Writer |
| DHT22 temperature and humidity | 1 | Writer (also detects fire by heat) |
| Raspberry Pi Camera Module (CSI ribbon) | 1 | Writer (victim detection) |
| GPS GY-NEO6MV2 (u-blox NEO-6M) | 1 | gateway dongle |
| Battery 2200 mAh | 2 | one per robot |
| Small battery | 5 | one per beacon |
| Perforated board | 5 | robot boards and beacons |
| Breadboard | 1 | bench tests |
| 10 kΩ resistors | — | DHT22 pull-up, MQ2 and HC-SR04 echo dividers |
| Laptop with Ubuntu 24.04 | 1 or 2 | gateway at the entrance + command post (one laptop can do both) |

Also needed for each robot: a 5 V 3 A step-down (buck) converter for the Pi, a chassis, and
wires. The 2200 mAh packs are assumed to be **3S LiPo (11.1 V)**; for 2S packs see Step 1.1.

**Not in the parts list (optional):**
- **IR flame sensor:** fire is detected from the DHT22 temperature instead.
- **Beacon dispenser servo:** beacons are placed by hand where the Writer asks (Step 8).

### What each unit carries

| Unit | Parts |
|---|---|
| **Writer robot** | Pi 4 · Pi Camera · ESP32 + Ra-02 · LD06 LiDAR · HC-SR04 · MQ2 · DHT22 · 2 motors + 2 encoders · 1 L298N · 2200 mAh pack · 5 V buck |
| **Executor robot** | Pi 4 · ESP32 + Ra-02 · ToF scanner (second ESP32 + 3 × VL53L0X on a servo) · MPU-6050 · HC-SR04 · 2 motors + 2 encoders · 1 L298N · 2200 mAh pack · 5 V buck |
| **Beacons ×5** | ESP32 + Ra-02 + antenna + small battery, on a perforated board |
| **Gateway** | ESP32 + Ra-02 dongle on the laptop's USB + NEO-6M GPS |
| **Command post** | Laptop (can be the gateway laptop) |

All LoRa boards (beacons, dongle, both robots) use the **same radio settings file**
(`firmware/lora_network/lib/config/livingmap_config.h`): 433.5 MHz, SF7, 125 kHz, sync word 0x12.

---

## Step 1. Wire the robots

Both robots share the same base wiring (motors, encoders, ultrasonic, LoRa). The Writer adds
the LD06 and its sensors; the Executor adds the ToF scanner and the MPU-6050.

Executor wiring diagrams: [scanner ESP32](figures/wiring/1_esp32_scanner.png),
[robot ESP32 + Pi + L298N](figures/wiring/2_esp32_robot_raspberry.png),
[power](figures/wiring/3_power.png), [Pi header](figures/wiring/4_raspberry_pi_header.png).

### 1.1 Power

| Source | Feeds | Notes |
|---|---|---|
| 2200 mAh 3S pack (11.1 V) | L298N `12V` input | the motors see ≈ 9 V after the L298N drop |
| 5 V buck 3 A from the pack | Raspberry Pi 4 (USB-C or 5 V pins) | separate from the motor rail |
| 5 V buck | ESP32 `VIN` (both ESP32s on the Executor), HC-SR04, MQ2 | |
| L298N `5V` output or a second 5 V buck | scanner servo (Executor), 470 µF capacitor across it | never from an ESP32 or the Pi's 5 V pin |
| ESP32 3V3 pin | its sensors (VL53L0X, MPU-6050, encoders, DHT22, Ra-02) | |

**All grounds are connected together** (battery, L298N, Pi, both ESP32s, servo supply).
While an ESP32 is on USB, disconnect its `VIN` wire.
With 2S packs (7.4 V): the motors are weaker, and you must set `battery_empty_v: 7.0` and
`battery_full_v: 8.4` in `config/hardware/<robot>.yaml`.
A 2200 mAh pack runs a robot for about 30–45 minutes: charge both packs before a demonstration.

### 1.2 Motors: Raspberry Pi → L298N → motors (BCM numbering)

| L298N pin | Pi GPIO | L298N output |
|---|---|---|
| ENA | 4 | OUT1/OUT2 → **left** motor |
| IN1 / IN2 | 17 / 27 | |
| ENB | 24 | OUT3/OUT4 → **right** motor |
| IN3 / IN4 | 22 / 23 | |

Remove the ENA/ENB jumpers on the L298N, otherwise the speed (PWM) has no effect.

### 1.3 Raspberry Pi ↔ ESP32 (serial link, 921600 baud)

| Pi pin | Robot ESP32 |
|---|---|
| GPIO14 TXD (physical pin 8) | RX0 (GPIO3) |
| GPIO15 RXD (physical pin 10) | TX0 (GPIO1) |
| GND (physical pin 6) | GND |

Both sides are 3.3 V logic, so no level shifter is needed. On the Executor the chain is:

```
 scanner ESP32              robot ESP32                         Raspberry Pi 4
 3 x VL53L0X + servo        LoRa, IMU, encoders, ultrasonic
   GPIO17 (TX2) ──────────► GPIO16 (RX2)
                115200      TX0 ─────────────────────────────► GPIO15 RXD
                            RX0 ◄───────────────────────────── GPIO14 TXD
                                          921600
   GND ──────────────────── GND ────────────────────────────── GND
```

The robot ESP32 passes the scanner's `S` lines to the Pi unchanged, so the Pi software is the
same as with any other scanner.

### 1.4 Robot ESP32 connections (`firmware/robot_esp32/robot_config.h`)

| Part | ESP32 pins | Robot |
|---|---|---|
| Ra-02 LoRa | NSS 5, SCK 18, MISO 19, MOSI 23, RST 14, DIO0 26, 3V3 | both |
| Left encoder (optical fork) | DO → IO32, VCC → 3V3, GND | both |
| Right encoder (optical fork) | DO → IO36 (VP), VCC → 3V3, GND | both |
| HC-SR04 ultrasonic (front) | VCC 5 V, TRIG → IO2, ECHO → 10 kΩ → IO35 → 2 × 10 kΩ → GND | both |
| LD06 LiDAR | TX → IO16 (230400 baud), PWM/motor → IO17, 5 V | Writer |
| MQ2 gas | AO → divider (10 kΩ/10 kΩ) → IO34, DO → divider → IO27, VCC 5 V | Writer |
| DHT22 | data → IO4, 10 kΩ pull-up to 3V3 | Writer |
| MPU-6050 | SDA 21, SCL 22, AD0 → GND (address 0x68), 3V3 | Executor |
| Scanner ESP32 link | IO16 (RX2) ← scanner ESP32 IO17 (TX2), common GND | Executor |

### 1.5 Scanner ESP32 connections (Executor, `firmware/scanner_esp32/scanner_esp32.ino`)

| Part | Scanner ESP32 pins |
|---|---|
| VL53L0X ×3 | SDA → IO21, SCL → IO22 (shared by all three), VIN → 3V3, GND |
| XSHUT of sensors 1, 2, 3 | IO25, IO33, IO15 |
| Servo (SG90 / MG90) | signal → IO13, + and − on the separate 5 V rail |
| Link to the robot ESP32 | IO17 (TX2) → robot ESP32 IO16 |
| Power | VIN ← 5 V buck, GND common |

**Encoders:** each optical fork has one output, so direction comes from the motor command
(`encoder_mode: single`). Fix a slotted disc on each motor shaft (or wheel) so it turns
through the fork. Power the encoders from 3V3 so their output stays safe for the ESP32.

**ToF scanner (Executor):** fix the three VL53L0X on the servo horn, **120° apart**, facing
outwards, with sensor 1 facing forward when the servo is at its start angle (30°). The servo
sweeps 115° back and forth, so each sensor covers its own third of the circle and every sweep
is a full 360° scan (72 points, 5° apart, up to about 2 m, about one scan per second). Mount it
on top of the robot with nothing blocking the beams, and leave slack in the wires for the sweep.

The scanner ESP32 prints one line per servo position:

```
S <servo_deg> <mm_1> <mm_2> <mm_3>        e.g.  S 35 812 0 1490   (0 = nothing seen)
```

The Pi (`serial_hub`) turns each sweep into `/executor/scan`. Where the sensors point is
set in `config/hardware/executor.yaml`: `tof_servo_start_deg` (servo angle where sensor 1 faces
forward), `tof_mount_deg` (0, 120, 240) and `tof_sweep_sign` (-1 if a larger servo angle turns
the sensors anticlockwise). If you change the sweep (`SCAN_*`, `TOF_MAX_MM`), change it in
`scanner_esp32.ino`, `robot_config.h` and `executor.yaml` together.

**Without a second ESP32:** wire the VL53L0X and the servo to the robot ESP32 on the same pins
as in 1.5 and set `SCANNER` to `SCANNER_TOF` in `robot_config.h`; it then runs
`firmware/robot_esp32/my_scanner.cpp` itself.

**Swapping parts between robots:** in `robot_config.h`, `SCANNER` chooses LD06 or ToF and
`IMU_ENABLED` chooses where the MPU-6050 is. Then update `use_imu_yaw`, `lidar_bins` and
`lidar_range_max_m` in `config/hardware/<robot>.yaml`.

### 1.6 Pi Camera (Writer, victim detection)

The camera is read by the **Writer's Raspberry Pi**, not by the ESP32: `victim_camera` runs YOLO
person detection on the Pi and publishes each confirmed person on `/writer/victims`;
`event_fusion` turns it into a VICTIM event, and the Writer asks for a beacon there.

- Plug the ribbon into the Pi 4's **CAMERA** connector (between the HDMI and audio ports),
  Pi powered off, blue side towards the audio jack.
- Mount the camera at the front, facing forward, level, about 15-25 cm high so a person (or
  the victim dummy) fills part of the image within 2-3 m.
- `config/hardware/writer.yaml`, `victim_camera`: `source: libcamera`, and the field of view of
  your module: Camera Module 3 `hfov_deg: 53.0`, `vfov_deg: 41.0` (640×480); Camera Module v2
  `62.2` / `48.8`. If the camera is turned, set `camera_yaw_deg` (left positive).

**Check:** before powering, verify every ground and that no 5 V reaches an ESP32 input
(HC-SR04 ECHO and MQ2 outputs go through their dividers).

---

## Step 2. Wire the beacons and the gateway dongle

Each beacon and the dongle: ESP32 + Ra-02 with the same pins as in 1.4 (NSS 5, SCK 18,
MISO 19, MOSI 23, RST 14, DIO0 26, 3V3, GND), soldered on a perforated board. Each beacon
runs from one small battery. **Connect the antenna before powering a board that transmits.**
Details: [`firmware/lora_network/README.md`](../firmware/lora_network/README.md) §7.

**GPS on the gateway dongle:** NEO-6M TX → dongle ESP32 IO16, NEO-6M RX → IO17, VCC → 3V3
(or 5 V), GND. The dongle copies the GPS position sentences to the laptop over the same USB
cable, so no extra adapter is needed. Put the GPS antenna where it sees the sky.

---

## Step 3. Flash the firmware

Arduino IDE 2 or arduino-cli with these, all from the Library Manager:
- board package **esp32 by Espressif (3.x)**;
- library **LoRa** by Sandeep Mistry (0.8.0);
- library **DHT sensor library** by Adafruit (Writer);
- libraries **Adafruit_VL53L0X** by Adafruit and **ESP32Servo** (Executor scanner ESP32).

Board: **ESP32 Dev Module**.

| Board | Sketch | Setting |
|---|---|---|
| Writer ESP32 | `firmware/robot_esp32/` | `#define ROBOT_IS_WRITER 1` |
| Executor ESP32 | `firmware/robot_esp32/` | `#define ROBOT_IS_WRITER 0` |
| Executor scanner ESP32 | `firmware/scanner_esp32/` | — |
| Gateway dongle | `firmware/lora_network/ready_to_upload/dongle/` | — (GPS forwarding is on) |
| Each beacon (×5) | `firmware/lora_network/ready_to_upload/beacon/` | — |
| Any new board, first | `firmware/lora_network/ready_to_upload/radio_check/` | checks the Ra-02 wiring |

**Unplug the robot ESP32's USB cable after flashing**: its serial port is shared with the Pi link.

**Check:** on the serial monitor (robots 921600 baud, scanner, dongle and beacons 115200):
- Writer ESP32: `INFO` shows `radio=1 encoders=1 ultrasonic=1` and `lidar_packets` rising;
  `ENC` lines change when a wheel is turned by hand; `US` lines follow your hand in front of
  the ultrasonic sensor.
- Scanner ESP32 alone (USB): `# tof scanner: sensors 1 1 1` (repeated every 5 s); the servo
  sweeps and `S ...` lines arrive (about 20 per second); a hand in front of a sensor changes
  its distance.
- Executor ESP32 (scanner powered and linked): `INFO` shows `imu=1 tof_scanner=remote` and
  `scan_lines` rising; the same `S ...` lines appear. `# scanner silent` means no line arrives
  on IO16: check the scanner's power, IO17 → IO16 and the common GND.
- Beacon: `STATUS` shows the radio settings. Dongle: `PING` → `PONG`; outdoors, `$GPGGA` lines
  appear once per second.

---

## Step 4. Prepare the computers

### 4.1 Operating system

Ubuntu 24.04 64-bit with ROS 2 Jazzy on every machine: Ubuntu Server 24.04 64-bit on both
robots' Pi 4 Model B (on the 32 GB cards), Ubuntu 24.04 desktop on the laptop(s).

### 4.1b Raspberry Pi OS instead of Ubuntu: ROS 2 in Docker

ROS 2 Jazzy has ready-made packages only for Ubuntu 24.04. On **Raspberry Pi OS (64-bit,
Debian)**, run it in a container instead; the robot code is the same:

```bash
curl -fsSL https://get.docker.com | sudo sh && sudo usermod -aG docker $USER   # then log out and in
sudo raspi-config nonint do_serial_cons 1 && sudo raspi-config nonint do_serial_hw 0
echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt && sudo reboot
# after the reboot, with the repository in ~/RASTSYP14:
~/RASTSYP14/docker/run_robot.sh            # builds the image once, then a shell with the workspace built
~/RASTSYP14/docker/run_robot.sh writer     # or straight into the Writer (camera off)
~/RASTSYP14/docker/run_robot.sh executor   # or straight into the Executor
```

The container uses the host network (ROS 2 discovery with the laptops) and sees the serial port
and the GPIO chips. The Pi Camera is not passed through: run the Writer with `camera:=false`
(the arena markers still report the victims). Steps 4.2 and 4.3 are then already covered.

### 4.2 Serial port on the robot Raspberry Pis

In `/boot/firmware/config.txt` add:
```
enable_uart=1
dtoverlay=disable-bt
```
then `sudo systemctl disable hciuart`, remove `console=serial0,115200` from
`/boot/firmware/cmdline.txt` and reboot. GPIO14/15 then use the full UART as `/dev/ttyAMA0`
(the default mini UART loses data at 921600 baud).

### 4.3 Install and build

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-slam-toolbox ros-jazzy-nav2-amcl \
     python3-serial python3-yaml python3-lgpio
sudo usermod -aG dialout,gpio $USER          # serial port + GPIO without sudo (log out and in)
git clone https://github.com/nadasaidani63/RASTSYP14.git ~/RASTSYP14
cd ~/RASTSYP14 && colcon build --symlink-install && source install/setup.bash
```

**Writer only: Pi Camera and YOLO.**
```bash
sudo apt install python3-opencv gstreamer1.0-libcamera libcamera-tools python3-venv
grep -q camera_auto_detect=1 /boot/firmware/config.txt || echo camera_auto_detect=1 | sudo tee -a /boot/firmware/config.txt
sudo reboot
cam -l                                             # must list the camera module
cd ~/RASTSYP14
python3 -m venv --system-site-packages .venv && source .venv/bin/activate
pip install ultralytics
pip uninstall -y opencv-python opencv-python-headless   # keep apt's OpenCV: it has GStreamer
python3 -c "import cv2; print('GStreamer:', 'YES' in cv2.getBuildInformation().split('GStreamer:')[1].split(chr(10))[0])"
yolo export model=yolov8n-pose.pt format=ncnn imgsz=320  # ~3x faster on a Pi 4
```
The Pi camera is read through GStreamer, which only apt's OpenCV supports: `ultralytics`
installs the pip `opencv-python` wheel, so remove it as above (the check must print
`GStreamer: True`). Then set `model: yolov8n-pose_ncnn_model` in `config/hardware/writer.yaml`,
and run the Writer from this `.venv` (`source ~/RASTSYP14/.venv/bin/activate`).

Resource notes: both robots run on a **Raspberry Pi 4 Model B**. Check each board's memory with
`free -h` (the Pi 4 Model B exists in 1, 2, 4 and 8 GB):

| Robot | Runs | Memory needed |
|---|---|---|
| Writer | SLAM, Nav2, drivers, YOLO victim camera | **4 GB**, with a fan |
| Executor | AMCL, Nav2, drivers (no SLAM, no camera) | 2 GB or more |

If one board has only 2 GB, give the Writer the bigger one; with 2 GB on the Writer, add a
2 GB swap file and set `period_s: 1.0` for the camera.
The hardware launch already lowers the Nav2 update rates for the Pi 4
(`config/hardware/platform.yaml`).

**Check:** `ls /dev/ttyAMA0` exists on both robots and `ros2 pkg list | grep living_map` lists the packages.

---

## Step 5. Bench tests of each robot (robot on a box, wheels off the ground)

1. **Pins:** `ros2 run living_map_hardware motor_test --dry-run` prints the pin table.
2. **Motors and encoders:**
   `ros2 run living_map_hardware motor_test --config config/hardware/writer.yaml --encoder-port /dev/ttyAMA0`
   Each motor runs forward in turn and the line under it must say `OK`.
   - The motor runs backwards → set the last field of its line in `channels` to `1`.
   - The other side's count moves → the encoder cables are swapped.
   - No count at all → the slotted disc does not pass through the fork, or the encoder has no 3V3.
3. **Sensors (Writer):** `ros2 run living_map_hardware serial_hub --ros-args --params-file config/hardware/writer.yaml`, then
   - `ros2 topic hz /writer/scan` ≈ 10 Hz;
   - in RViz a wall in front of the robot appears on +x (otherwise set `lidar_yaw_offset_deg`);
   - `ros2 topic echo /writer/ultrasonic` follows your hand in front of the robot.
4. **Sensors (Executor):** same with `config/hardware/executor.yaml`, then
   - `ros2 topic hz /executor/scan` ≈ 1 Hz (one scan per servo sweep);
   - in RViz, walls within 2 m appear as 72 points around the robot; a wall in front appears on +x;
   - `ros2 topic echo /executor/imu` shows ≈ 9.8 m/s² on z;
   - `ros2 topic echo /executor/ultrasonic` follows your hand.
5. **Front stop:** with `hw_<robot>.launch.py` running and the wheels off the ground, send
   `ros2 topic pub -r 10 /<robot>/cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"` and put
   your hand 10 cm in front of the ultrasonic sensor: the wheels stop, and start again when you
   remove it.

---

## Step 6. Calibrate (on the floor)

| Value (`config/hardware/<robot>.yaml`, `base_driver`) | How to measure |
|---|---|
| `encoder_counts_per_m` | Mark 1 m. With `serial_hub` running, `ros2 topic echo /writer/wheel_ticks`, push the robot exactly 1 m straight: the change in counts. **Until it is set (0), the encoders are not used.** |
| `max_wheel_speed_mps` | `motor_test --duty 1.0` on the floor: distance / time |
| `track_width_m` | Centre of the left wheel (or track) to centre of the right one |
| `deadband` | Raise it if a motor hums without moving at low speed |

In `config/hardware/platform.yaml` set the real robot size with everything mounted
(`length_m`, `width_m`), and the LiDAR height and position. Nav2 and SLAM parameters are
generated from it at launch.

On the Writer also check the sensors in `ros2 topic echo /writer/payload/events`:
- **Gas:** the MQ2 warms up for 60 s, then lighter gas (unlit) near it gives a `gas` line.
- **Fire (heat):** the DHT22 takes its ambient baseline from its first 5 readings (10 s). A heat
  source within ~20 cm (hair dryer, hot-air gun, warm lamp) that raises it by 8 °C, or above
  45 °C, gives a `fire` line with `"source":"heat"`. Adjust `FIRE_RISE_C` / `FIRE_TEMP_C` in
  `robot_config.h` for your demonstration fire.
- **Victims (Pi Camera):** a person 1-3 m in front of the Writer appears on `/writer/victims`
  within about 2 s (3 of 5 frames must agree), then as a `victim` event. Debug image: set
  `publish_debug: true` and view `/writer/victim_camera/annotated` in RViz.

---

## Step 7. Configure the site

| What | Where |
|---|---|
| Command-post IP address | `hw_gateway.launch.py command_post_host:=<IP>` (or `config/hardware/gateway.yaml`) |
| Gateway GPS position and map heading | `config/hardware/gps_anchor.yaml`. With the gateway launch **stopped**, survey with the GPS on the dongle: `ros2 run living_map_hardware gps_anchor_tool --port /dev/ttyUSB0 --baud 115200 --out config/hardware/gps_anchor.yaml --compass-bearing <deg>` (2 minutes, outdoors). Or type the coordinates from a phone |
| Gateway position in the map | `map_x`, `map_y` in the same file (the Writer's start pose is the map origin) |
| Arena layout, robot start positions, event markers | `config/arena/arena.yaml`: see [the arena page](ARENA.md). Correct it to the built arena |
| Executor waiting position | from `executor_start` in `config/arena/arena.yaml` (override with `start_x`, `start_y`, `start_yaw` of `hw_executor.launch.py`) |
| ROS domains | inside (Writer, Executor, gateway): `export ROS_DOMAIN_ID=42`; command post: `export ROS_DOMAIN_ID=43` |

Before each run, send `ERASE` to every beacon (memories are kept in flash on purpose), and
give the 5 switched-on beacons to the teammate who follows the Writer (Step 8).

---

## Step 8. Run a mission

Place the robots as on the [arena page](ARENA.md#setting-up-before-a-run) first.

| # | Machine | Command |
|---|---|---|
| 1 | Command post | `ros2 launch living_map_bringup hw_command_post.launch.py` → open http://localhost:8081 |
| 2 | Gateway | `ros2 launch living_map_bringup hw_gateway.launch.py command_post_host:=<command-post IP>` (`127.0.0.1` when both run on the same laptop, in two terminals with their own `ROS_DOMAIN_ID`) |
| 3 | Writer, at its arena start (home room, facing north) | `source ~/RASTSYP14/.venv/bin/activate && ros2 launch living_map_bringup hw_writer.launch.py`. It drives the arena video route; add `guided:=false` to explore by frontiers instead, `camera:=false` to run without the Pi Camera |
| 4 | Executor, beside it | `ros2 launch living_map_bringup hw_executor.launch.py` |
| 5 | Gateway laptop, 2nd terminal | `ros2 topic echo /writer/beacon_drop_result` (domain 42): where to place each beacon |
| 6 | Dashboard | Start exploration; then dispatch the Executor mission |

**Placing beacons (no dispenser):** a teammate follows the Writer with the 5 beacons, switched
on and erased. When the policy decides to drop one, `/writer/beacon_drop_result` shows
`"stage": "manual_placement"` with the beacon ID and its map position (`x`, `y`): the robot's
current spot. Put the beacon on the floor there, behind the robot. The Writer keeps sending the
memory by LoRa until the new beacon answers (`"stage": "confirmed"`, up to 5 minutes).

What happens:
1. The Writer explores with SLAM and frontier exploration. When it senses an event it asks for
   a beacon, writes the memory into it over LoRa and waits for the beacon's confirmation.
2. Beacons advertise their memories and relay each other's to the gateway, which
   translates positions to GPS and forwards them to the command post.
3. The Writer returns (battery reserve, recall or exploration done) or is lost: the memories stay in the beacons.
4. The command post briefs the Executor at the entrance (map + memories over the entrance Wi-Fi).
5. The Executor localizes in the Writer's map, drives through the beacons, acts on each target
   and writes RESOLVED (or SUSPECT when its LiDAR contradicts a blocked path) back into the beacon.
6. The dashboard shows the robots, memories and results live; E-STOP and recall reach the robots
   through the gateway heartbeat within 5 s.

**What travels where:** inside the arena everything goes by LoRa through the beacons (memories,
writes, write-backs, robot telemetry every 5 s, gateway heartbeat with E-STOP and recall).
The entrance Wi-Fi carries only the briefing and the Writer's map. The gateway ↔ command post
link is TCP with store and forward (outages are buffered on both ends).

---

## Step 9. Acceptance checklist

| Requirement | Test | Pass when |
|---|---|---|
| Autonomous exploration without GPS | Writer explores the arena from the entrance | map grows on the dashboard; Writer avoids walls |
| Event detection | gas (lighter gas near MQ2), fire (heat source near the DHT22), blocked path; victim (a person or a dummy in front of the Pi Camera) | one event per stimulus on the dashboard, at the right place |
| Beacon placement and write | each event | the beacon placed where asked confirms the memory (`writer/beacon_drop_result`: `confirmed`) |
| Front stop | drive the Executor slowly toward a box | it stops before touching it (ultrasonic) |
| Multi-hop relay | far beacon out of gateway range | its memory still reaches the gateway via another beacon |
| GPS translation | any memory | latitude/longitude shown at the command post |
| Writer loss | switch off the Writer mid-mission | memories remain and the Executor mission still runs |
| Executor inherits the memory | dispatch from the dashboard | Executor reaches each target, avoids hazards |
| Write-back | after each target | beacon shows RESOLVED on the dashboard |
| SUSPECT | remove a recorded blockage | Executor marks it SUSPECT (confidence 0) |
| E-STOP | press E-STOP | every robot stops within 5 s and stays stopped |
| Link outage | unplug the gateway network | snapshots are delivered when the link returns |
| LiDAR loss | unplug the LiDAR while the Writer drives (keep a hand on E-STOP) | the robot stops (ultrasonic front stop at the latest); if it keeps driving, record it as a known limit |

---

## Step 10. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| No `/writer/scan` | LiDAR TX not on IO16, or `LIDAR_MOTOR_ON_LEVEL` wrong; check `INFO` lidar counters |
| No `/executor/scan` | No `S` lines on the scanner ESP32's serial monitor: check its power. `S` lines there but `# scanner silent` on the robot ESP32: check IO17 → IO16 and the common GND. `ERR tof_N_not_found`: check SDA/SCL and the XSHUT wire of sensor N. Servo not sweeping: check its 5 V supply and common GND. `S` lines but no scan: the servo angle must go back and forth (a sweep ends when it turns back) |
| Executor scan rotated or mirrored | sensor 1 not facing forward at `tof_servo_start_deg` (set `lidar_yaw_offset_deg`), or the servo turns the other way (`tof_sweep_sign: -1`) in `executor.yaml` |
| Robot will not drive forward | the ultrasonic sees something closer than `front_stop_m` (check `/<robot>/ultrasonic`; a cable in front of the sensor is enough) |
| No `$GPGGA` lines from the dongle | GPS TX not on IO16, or indoors: the NEO-6M needs the sky (first fix can take several minutes) |
| Garbled serial lines | mini UART still active: redo Step 4.2; ESP32 USB cable still plugged in |
| `ERR radio_init_failed` | Ra-02 wiring or 3V3 supply; run `radio_check` |
| Beacons never confirm a WRITE | different radio settings on one board: reflash all from the same `livingmap_config.h` |
| Driver log: "no fresh encoder data" | `encoder_counts_per_m` still 0, or no `ENC` lines (check `INFO encoders=1`) |
| Robot spins slowly or stalls when turning | raise `deadband`; check `speed_control: true` and the encoders |
| Writer map drifts when turning | turn more slowly (`angular_radps` in `platform.yaml`); the Writer has no gyro, SLAM corrects its heading from the LiDAR |
| Executor heading drifts | check `use_imu_yaw: true` and that the MPU-6050 was still at power-on (gyro calibration) |
| Executor lost | brief it while it is at the entrance (it needs the Writer's map); check `start_x/start_y`; its scanner sees only 2 m, so start it close to a wall or corner it can recognise |
| Camera does not open | `cam -l` lists nothing: check the ribbon (both ends, blue side) and `camera_auto_detect=1`, then reboot. Listed but `cannot be opened`: OpenCV without GStreamer, remove the pip `opencv-python` (Step 4.3). Test: `gst-launch-1.0 libcamerasrc ! fakesink` |
| No victim found | Check the debug image (`publish_debug: true`); lower `conf` (0.35); more light; the person must be within `victim_max_range_m` (4 m) of a LiDAR return |
| Pi 4 slow or hot | add the fan; use the NCNN model; raise the camera `period_s` to 1.0 |

---

## Risks and fallbacks

| Risk | Fallback |
|---|---|
| Radio range underground shorter than expected | Before the mission, carry a powered beacon away from the gateway and note where its memories stop arriving; the placement policy drops relay beacons before the link fails |
| No dispenser | The Writer reports each drop with its map position; a teammate places the beacon there and the WRITE is repeated until it is confirmed |
| ToF scanner too short-sighted for AMCL in large rooms | Use the arena's walls within 2 m; drive the Executor slowly (0.20 m/s); the beacons give it fixed waypoints. Or swap scanners (LD06 on the Executor) with `SCANNER` |
| Victim detection false positives | Every frame stores a confidence; the command post picks targets by severity, then confidence; YOLO needs several frames in agreement |
| SLAM drift in feature-poor corridors | Slow turns, LD06 scan matching; beacons give the Executor fixed, physically reached waypoints |
| Beacon battery life | One advertisement every 10 s; memories are kept in flash, so a reboot loses nothing |
| Fire not detected by heat | Lower `FIRE_RISE_C`, or bring the heat source closer; the DHT22 reads only every 2 s and reacts slowly |
| Camera fails on the day | `camera:=false`: gas, fire and blocked-path events still work, victims are not detected; or a USB webcam (`source: "0"`) |

---

## Known limits

- Single-channel encoders cannot tell direction: the commanded direction is used, so a
  wheel pushed backwards by an obstacle is counted wrongly. SLAM (Writer) and AMCL (Executor)
  correct the pose. Speeds are kept low (0.18-0.20 m/s).
- The Writer has no gyro: its heading comes from the encoders and is corrected by SLAM.
- The Executor's ToF scanner gives 72 points up to about 2 m, about once per second: AMCL needs
  walls within that range, and fast turns blur the scan.
- Fire is detected from heat (DHT22) only: it reacts in a few seconds and only near the source.
- Victim distance comes from the LiDAR along the camera bearing (or a box-size guess): good
  to about ±0.3 m within 3 m. One Pi 4 runs YOLO at about 2 images per second.
- LoRa is half-duplex and shared by memories, telemetry and heartbeats; beyond about ten
  beacons, increase `telemetry_period_s` and `heartbeat_period_s`.
- The Executor needs the Writer's map before entering (briefing at the entrance).
- The LiDAR driver expects the LD06/LD19 packet format (`living_map_hardware/ld06.py`); the
  ToF scanner sends `S` lines (`living_map_hardware/tof_scan.py`).
- One gateway: it is a single point of failure for the outside link (memories stay in the beacons).
