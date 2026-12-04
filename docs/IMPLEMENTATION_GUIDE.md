# Building the LivingMap prototype: step-by-step implementation guide

This guide turns the repository into the working prototype: two tracked robots, five LoRa
beacons, a gateway at the mine entrance and a command post. Follow the steps in order:
each one ends with a check, so a problem is found where it appears.

The same software runs in simulation and on the robots. The decision-making code (Writer
exploration, beacon policy, Executor planning, gateway, command post) is shared. Only the
layer that touches the world changes:

| Function | In simulation | On the prototype |
|---|---|---|
| Robot motion and odometry | Gazebo physics | `base_driver` (L298N + track encoders + gyro) |
| LiDAR, IMU | Gazebo sensors | robot ESP32 → `serial_hub` (LD06 LiDAR, MPU6050) |
| Event detection (victim, gas, fire, blocked path) | event zones in `config/events.yaml` | `event_fusion` (MQ2, flame sensor, LiDAR) + `victim_camera` (YOLO) |
| Beacon drop | instantaneous | servo dispenser + LoRa WRITE, confirmed by the beacon (`lora_bridge`) |
| Radio mesh | `living_map_radio` model | real LoRa beacons + `lora_bridge` on every machine |
| Gateway ↔ command post link | `living_map_link_sim` | `living_map_uplink` (TCP, store and forward) |
| Executor localization | shared simulated odometry | AMCL in the Writer's map |

```
            MINE SIDE  (ROS_DOMAIN_ID=42, Wi-Fi only at the entrance)          OUTSIDE (ROS_DOMAIN_ID=43)
 ┌──────────── Writer (Pi 4) ──────────┐                                ┌──── Command-post laptop ────┐
 │ SLAM Toolbox · Nav2 · writer ·       │                                │ command_post + dashboard    │
 │ frontier explorer · beacon_manager   │       ┌──── Gateway Pi ────┐   │   http://localhost:8081     │
 │ event_fusion · victim_camera (YOLO)  │       │ gateway            │   │ command_post_uplink         │
 │ lora_bridge · base_driver            │       │ lora_bridge        │◄──┤   (TCP server)              │
 │ serial_hub ─UART─ ESP32 ─ Ra-02 LoRa │~~~LoRa│ serial_hub ─USB─   │TCP└─────────────────────────────┘
 │   LD06 · MPU6050 · encoders · MQ2 ·  │ mesh  │   LoRa dongle      │
 │   flame · DHT22 · servo dispenser    │  via  │ gateway_uplink     │
 └──────────────────────────────────────┘beacons└────────────────────┘
 ┌──────────── Executor (Pi 4) ─────────┐   ▲
 │ AMCL in the Writer's map · Nav2 ·    │   │  ADVERT / WRITE / RESOLVE (34 bytes)
 │ executor (+ SUSPECT check)           │~~~┘  + robot telemetry and gateway heartbeat
 │ lora_bridge · base_driver            │      (ADVERT frames with reserved IDs ≥ 0xFF00)
 │ serial_hub ─UART─ ESP32 ─ Ra-02 LoRa │
 │   LD06 · MPU6050 · encoders          │
 └──────────────────────────────────────┘
```

---

## Step 0. What you need

| Unit | Qty | Parts |
|---|---|---|
| **Writer robot** | 1 | TP101 tank chassis (2 track motors 6-12 V) + 2 track encoders · Raspberry Pi 4 Model B (4 GB or more) · ESP32 DevKit · Ai-Thinker Ra-02 433 MHz + antenna · LD06 LiDAR · MPU6050 · 1 × L298N · MQ2 gas sensor · IR flame sensor · DHT22 · Pi Camera Module 3 (or USB webcam) · MG996R servo + beacon dispenser (5 beacons) · 3S 12 V battery · 5 V buck converters (Pi, servo) · logic-level shifter · 3 × 10 kΩ resistors |
| **Executor robot** | 1 | Same base and electronics as the Writer, **without** the dispenser, gas, flame, DHT22 and camera. Raspberry Pi 4 Model B (2 GB or more) |
| **Beacons** | 5 | ESP32 DevKit + Ra-02 + antenna + battery |
| **Gateway** | 1 | Raspberry Pi (or laptop) + LoRa dongle (ESP32 + Ra-02, on USB) + optional USB GPS |
| **Command post** | 1 | Laptop with Ubuntu 24.04 |

All LoRa boards (beacons, dongle, both robots) use the **same radio settings file**
(`firmware/lora_network/lib/config/livingmap_config.h`): 433.5 MHz, SF7, 125 kHz, sync word 0x12.

---

## Step 1. Wire the robots

Both robots share the same base wiring. The Writer adds the payload (sensors, camera, dispenser).

### 1.1 Power

| Source | Feeds | Notes |
|---|---|---|
| 3S battery (≈ 12 V) | L298N `12V` input | motors see ≈ 10 V after the L298N drop (rated 6-12 V) |
| 5 V buck 3 A | Raspberry Pi 4 (USB-C) | separate from the motor rail |
| 5 V buck | MG996R servo (Writer) | the servo draws peaks of 1-2 A |
| Pi 5 V / 3V3 pins | ESP32 (5V pin), sensors | |

**All grounds are connected together** (battery, L298N, Pi, ESP32, servo supply).

### 1.2 Motors: Raspberry Pi → L298N → tracks (BCM numbering)

| L298N pin | Pi GPIO | L298N output |
|---|---|---|
| ENA | 4 | OUT1/OUT2 → **left** track motor |
| IN1 / IN2 | 17 / 27 | |
| ENB | 24 | OUT3/OUT4 → **right** track motor |
| IN3 / IN4 | 22 / 23 | |

Remove the ENA/ENB jumpers on the L298N, otherwise the speed (PWM) has no effect.

### 1.3 Raspberry Pi ↔ ESP32 (serial link, 921600 baud)

Pi GPIO14 (TXD) → ESP32 RX0 · Pi GPIO15 (RXD) ← ESP32 TX0 · GND–GND (both 3.3 V logic).

### 1.4 ESP32 connections (`firmware/robot_esp32/robot_config.h`)

| Part | ESP32 pins | Robot |
|---|---|---|
| Ra-02 LoRa | NSS 5, SCK 18, MISO 19, MOSI 23, RST 14, DIO0 26, 3V3 | both |
| MPU6050 | SDA 21, SCL 22, AD0 → GND (address 0x68) | both |
| LD06 LiDAR | TX → level shifter → IO16 (230400 baud), motor enable IO17 | both |
| Left track encoder | A → IO32, B → IO33, VCC → 3V3 | both |
| Right track encoder | A → IO36 (VP), B → IO39 (VN), VCC → 3V3 | both |
| MQ2 gas | AO → divider (10 kΩ/10 kΩ) → IO34, DO → level shifter → IO27 | Writer |
| IR flame | DO → IO25 | Writer |
| DHT22 | data → IO4, 10 kΩ pull-up to 3V3 | Writer |
| MG996R dispenser | signal → IO13 (own 5 V supply) | Writer |

Encoder notes: powering them from 3V3 keeps their outputs safe for the ESP32 (a 5 V-only
encoder needs the level shifter). IO36/IO39 have no internal pull-up: open-collector encoders
need a 10 kΩ pull-up to 3V3 there (most Hall encoder boards already have one). Encoders with
a single output (slotted disc): wire A only, then set `ENCODER_QUADRATURE 0` (firmware) and
`encoder_mode: single` (`config/hardware/<robot>.yaml`).

### 1.5 Camera (Writer)

Pi Camera Module 3 on the CSI ribbon (`victim_camera` `source: libcamera`). A USB webcam also
works: set `source: "0"` and its field of view in `config/hardware/writer.yaml`.

**Check:** before powering, verify every ground and that no 5 V reaches an ESP32 input.

---

## Step 2. Wire the beacons and the gateway dongle

Each beacon and the dongle: ESP32 + Ra-02 with the same pins as in 1.4 (NSS 5, SCK 18,
MISO 19, MOSI 23, RST 14, DIO0 26, 3V3, GND). **Connect the antenna before powering a board
that transmits.** Details: [`firmware/lora_network/README.md`](../firmware/lora_network/README.md) §7.

---

## Step 3. Flash the firmware

Arduino IDE 2 or arduino-cli with: board package **esp32 by Espressif (3.x)**, library **LoRa**
by Sandeep Mistry (0.8.0), library **DHT sensor library** by Adafruit (Writer).

| Board | Sketch | Setting |
|---|---|---|
| Writer ESP32 | `firmware/robot_esp32/` | `#define ROBOT_IS_WRITER 1` |
| Executor ESP32 | `firmware/robot_esp32/` | `#define ROBOT_IS_WRITER 0` |
| Gateway dongle | `firmware/lora_network/ready_to_upload/dongle/` | — |
| Each beacon (×5) | `firmware/lora_network/ready_to_upload/beacon/` | — |
| Any new board, first | `firmware/lora_network/ready_to_upload/radio_check/` | checks the Ra-02 wiring |

**Unplug the robot ESP32's USB cable after flashing**: its serial port is shared with the Pi link.

**Check:** on the serial monitor (robots 921600 baud, dongle and beacons 115200):
- robot ESP32: `INFO` shows `radio=1 imu=1 encoders=1`; `PING` → `PONG`; `ENC` lines change
  when a track is turned by hand; `L ...` lines arrive when the LiDAR spins.
- beacon: `STATUS` shows the radio settings; dongle: `PING` → `PONG`.

---

## Step 4. Prepare the computers

### 4.1 Operating system

Ubuntu 24.04 64-bit with ROS 2 Jazzy on every machine (Ubuntu Server 24.04 64-bit for Raspberry Pi
on both robots' Pi 4 Model B and on the gateway).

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
# Writer only (victim camera):
sudo apt install python3-opencv gstreamer1.0-libcamera
pip install ultralytics
yolo export model=yolov8n-pose.pt format=ncnn imgsz=320   # ~3x faster on a Pi 4
git clone https://github.com/nadasaidani63/RASTSYP14.git ~/RASTSYP14
cd ~/RASTSYP14 && colcon build --symlink-install && source install/setup.bash
```

Use OpenCV from apt (it supports GStreamer, which the Pi camera needs), not the pip
`opencv-python` wheel. With the NCNN export, set `model: yolov8n-pose_ncnn_model` in
`config/hardware/writer.yaml`.

Resource notes: both robots run on a **Raspberry Pi 4 Model B**. Check each board's memory with
`free -h` (the Pi 4 Model B exists in 1, 2, 4 and 8 GB):

| Robot | Runs | Memory needed |
|---|---|---|
| Writer | SLAM, Nav2, YOLO camera, drivers | **4 GB or more**, with a fan |
| Executor | AMCL, Nav2, drivers (no SLAM, no camera) | 2 GB or more |

If the Writer's board has only 2 GB, give it the 4 GB board (the Executor works with the smaller one).
If both have 2 GB, add a 2 GB swap file on the Writer and launch it with `camera:=false`
(gas, flame and blocked-path events still work), or set `period_s: 1.0` for the camera.
The hardware launch already lowers the Nav2 update rates for the Pi 4
(`config/hardware/platform.yaml`).

**Check:** `ls /dev/ttyAMA0` exists on both robots and `ros2 pkg list | grep living_map` lists the packages.

---

## Step 5. Bench tests of each robot (robot on a box, tracks off the ground)

1. **Pins:** `ros2 run living_map_hardware motor_test --dry-run` prints the pin table.
2. **Motors and encoders:**
   `ros2 run living_map_hardware motor_test --config config/hardware/writer.yaml --encoder-port /dev/ttyAMA0`
   Each track runs forward in turn and the line under it must say `OK`.
   - The track runs backwards → set the last field of its line in `channels` to `1`.
   - The track runs forward but its count goes down → set `encoder_invert_left/right: true`.
   - The other track's count moves → the encoder cables are swapped.
3. **Sensors:** `ros2 run living_map_hardware serial_hub --ros-args -p robot_id:=writer`, then
   - `ros2 topic hz /writer/scan` ≈ 10 Hz;
   - `ros2 topic echo /writer/imu` shows ≈ 9.8 m/s² on z;
   - in RViz a wall in front of the robot appears on +x (otherwise set `lidar_yaw_offset_deg`).
4. Repeat on the Executor with `config/hardware/executor.yaml` and `robot_id:=executor`.

---

## Step 6. Calibrate (on the floor)

| Value (`config/hardware/<robot>.yaml`, `base_driver`) | How to measure |
|---|---|
| `encoder_counts_per_m` | Mark 1 m. With `serial_hub` running, `ros2 topic echo /writer/wheel_ticks`, push the robot exactly 1 m straight: the change in counts. **Until it is set (0), the encoders are not used.** |
| `max_wheel_speed_mps` | `motor_test --duty 1.0` on the floor: distance / time |
| `track_width_m` | Centre of the left track to centre of the right track (≈ 0.13 m) |
| `deadband` | Raise it if a track hums without moving at low speed |

In `config/hardware/platform.yaml` set the real robot size with everything mounted
(`length_m`, `width_m`), and the LiDAR height and position. Nav2 and SLAM parameters are
generated from it at launch.

On the Writer also check the sensors: the MQ2 warms up for 60 s; a lighter flame in front of
the flame sensor and a person in front of the camera produce events in `ros2 topic echo /writer/payload/events`
and `/writer/victims`.

---

## Step 7. Configure the site

| What | Where |
|---|---|
| Command-post IP address | `hw_gateway.launch.py command_post_host:=<IP>` (or `config/hardware/gateway.yaml`) |
| Gateway GPS position and map heading | `config/hardware/gps_anchor.yaml`, surveyed with `ros2 run living_map_hardware gps_anchor_tool --port /dev/ttyACM0 --out config/hardware/gps_anchor.yaml --compass-bearing <deg>` (or typed from a phone) |
| Gateway position in the map | `map_x`, `map_y` in the same file (the Writer's start pose is the map origin) |
| Executor waiting position | `start_x`, `start_y`, `start_yaw` arguments of `hw_executor.launch.py` |
| ROS domains | mine side (Writer, Executor, gateway): `export ROS_DOMAIN_ID=42`; command post: `export ROS_DOMAIN_ID=43` |

Before each run, send `ERASE` to every beacon (memories are kept in flash on purpose) and
load 5 beacons in the dispenser.

---

## Step 8. Run a mission

| # | Machine | Command |
|---|---|---|
| 1 | Command post | `ros2 launch living_map_bringup hw_command_post.launch.py` → open http://localhost:8081 |
| 2 | Gateway | `ros2 launch living_map_bringup hw_gateway.launch.py command_post_host:=<laptop IP>` |
| 3 | Writer, at the entrance | `ros2 launch living_map_bringup hw_writer.launch.py` |
| 4 | Executor, beside it | `ros2 launch living_map_bringup hw_executor.launch.py start_x:=0.0 start_y:=-0.4` |
| 5 | Dashboard | Start exploration; then dispatch the Executor mission |

What happens:
1. The Writer explores with SLAM and frontier exploration. When it senses an event it
   drops a beacon, writes the memory into it over LoRa and waits for the beacon's
   confirmation.
2. Beacons advertise their memories and relay each other's to the gateway, which
   translates positions to GPS and forwards them to the command post.
3. The Writer returns (battery reserve, recall or exploration done) or is lost: the memories stay in the beacons.
4. The command post briefs the Executor at the entrance (map + memories over the entrance Wi-Fi).
5. The Executor localizes in the Writer's map, drives through the beacons, acts on each target
   and writes RESOLVED (or SUSPECT when its LiDAR contradicts a blocked path) back into the beacon.
6. The dashboard shows the robots, memories and results live; E-STOP and recall reach the robots
   through the gateway heartbeat within 5 s.

**What travels where:** inside the mine everything goes by LoRa through the beacons (memories,
writes, write-backs, robot telemetry every 5 s, gateway heartbeat with E-STOP and recall).
The entrance Wi-Fi carries only the briefing and the Writer's map. The gateway ↔ command post
link is TCP with store and forward (outages are buffered on both ends).

---

## Step 9. Acceptance checklist

| Requirement | Test | Pass when |
|---|---|---|
| Autonomous exploration without GPS | Writer explores the arena from the entrance | map grows on the dashboard; Writer avoids walls |
| Event detection | victim (person), gas (lighter gas near MQ2), fire (flame), blocked path | one event per stimulus on the dashboard, at the right place |
| Beacon drop and write | each event | a beacon is released and its ADVERT confirms the memory (`writer/beacon_drop_result`) |
| Multi-hop relay | far beacon out of gateway range | its memory still reaches the gateway via another beacon |
| GPS translation | any memory | latitude/longitude shown at the command post |
| Writer loss | switch off the Writer mid-mission | memories remain and the Executor mission still runs |
| Executor inherits the memory | dispatch from the dashboard | Executor reaches each target, avoids hazards |
| Write-back | after each target | beacon shows RESOLVED on the dashboard |
| SUSPECT | remove a recorded blockage | Executor marks it SUSPECT (confidence 0) |
| E-STOP | press E-STOP | every robot stops within 5 s and stays stopped |
| Link outage | unplug the gateway network | snapshots are delivered when the link returns |
| LiDAR loss | unplug the LiDAR while the Writer drives (keep a hand on E-STOP) | the robot stops; if it keeps driving, record it as a known limit |

---

## Step 10. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| No `/writer/scan` | LiDAR TX not through the level shifter, or `LIDAR_MOTOR_ON_LEVEL` wrong; check `INFO` lidar counters |
| Garbled serial lines | mini UART still active: redo Step 4.2; ESP32 USB cable still plugged in |
| `ERR radio_init_failed` | Ra-02 wiring or 3V3 supply; run `radio_check` |
| Beacons never confirm a WRITE | different radio settings on one board: reflash all from the same `livingmap_config.h` |
| Driver log: "no fresh encoder data" | `encoder_counts_per_m` still 0, or no `ENC` lines (check `INFO encoders=1`) |
| Robot spins slowly or stalls when turning | raise `deadband`; check `speed_control: true` and the encoders |
| Map drifts when turning | check `use_imu_yaw: true` and that the MPU6050 was still at power-on (gyro calibration) |
| Executor lost | brief it while it is at the entrance (it needs the Writer's map); check `start_x/start_y` |
| Camera does not open | `gst-launch-1.0 libcamerasrc ! fakesink`; otherwise use a USB webcam (`source: "0"`) |
| Pi 4 slow or hot | add the fan; `camera:=false` to free CPU; use the NCNN model |

---

## Risks and fallbacks

| Risk | Fallback |
|---|---|
| Radio range underground shorter than expected | Before the mission, carry a powered beacon away from the gateway and note where its memories stop arriving; the placement policy drops relay beacons before the link fails |
| Dispenser jams | The Writer reports the failed drop with its map position; an operator places a blank beacon there and the WRITE is repeated until it is confirmed |
| Victim detection false positives | Every frame stores a confidence; the command post picks targets by severity, then confidence; YOLO needs several frames in agreement |
| SLAM drift in feature-poor corridors | Gyro yaw fused into odometry; beacons give the Executor fixed, physically reached waypoints |
| Beacon battery life | One advertisement every 10 s; memories are kept in flash, so a reboot loses nothing |
| Camera not supported under Ubuntu | Use a USB webcam (`source: "0"`) |

---

## Known limits

- Tracks slip when turning: heading comes from the gyro, straight-line distance from the
  encoders, and SLAM/AMCL correct the rest. Speeds are kept low (0.18-0.20 m/s).
- LoRa is half-duplex and shared by memories, telemetry and heartbeats; beyond about ten
  beacons, increase `telemetry_period_s` and `heartbeat_period_s`.
- The Executor needs the Writer's map before entering (briefing at the entrance).
- The LiDAR driver expects the LD06/LD19 packet format (`living_map_hardware/ld06.py`).
- One gateway: it is a single point of failure for the outside link (memories stay in the beacons).
