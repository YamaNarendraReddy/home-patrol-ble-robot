# Home Patrol & BLE Robot (ROS 2 Jazzy)

English | [日本語 (Japanese)](README.ja.md)

A deterministic **domestic care & patrol robot** stack built on **ROS 2 Jazzy**, designed for **Japanese elder-care / home robotics** reliability standards:

- **Sensor-Fusion Safety:** Combines wide-cone **Ultrasonic (HC-SR04)** with **ToF LiDAR** in `base_link` via **ROS 2 TF2** so transparent (glass) and dark-matte obstacles missed by optical sensors still trigger conservative avoidance and hardware emergency-stop (`< 0.25 m`).
- **Low-Latency Edge Vision (C++17 / V4L2):** Direct Linux `<linux/videodev2.h>` `mmap` capture (`YUYV` / `MJPEG`) with RAII buffer lifecycle and automatic synthetic fallback.
- **Medical-Grade BLE GATT Telemetry over MQTT:** Standard Bluetooth SIG **IEEE-11073 16-bit SFLOAT** decoding for **Pulse Oximeter (`0x1822` / `0x2A5F`)** and **Blood Pressure (`0x1810` / `0x2A35`)**, bridged to **MQTT 3.1.1** (`patrol/health/<id>/telemetry` & `.../alert`) and ROS 2 `/health/telemetry`.
- **Hardware-Ready Edge Firmware (ESP32 + RPi3 IndraOS-Light):** Non-blocking ESP32 firmware sweeping a servo-mounted HC-SR04, driving a local-reflex safety buzzer (`< 0.20 m`), streaming XOR-checksummed UART frames (`$US,<deg>,<m>*<CS>`), and advertising live BLE GATT health characteristics.

---

## System Architecture

```mermaid
flowchart LR
  ESP["ESP32 Edge Node (HC-SR04 + Servo + Buzzer + BLE GATT)"] -->|"$US,deg,m*CS (UART)"| Bridge["esp32_serial_bridge_node (C++)"]
  ESP -->|"BLE 0x2A5F / 0x2A35"| BLE["ble_gatt_mqtt_bridge (Python)"]
  V4L2["v4l2_camera_node (C++ V4L2 mmap)"] -->|"/camera/image_raw"| Vision["Edge Vision Stream"]
  Bridge -->|"/ultrasonic/range & /tof/scan"| Fusion["tof_ultrasonic_fusion_node (TF2)"]
  Fusion -->|"/patrol/obstacle (FusedObstacle)"| Nav["patrol_controller_node (TF2 odom->base_link)"]
  BLE -->|"/health/telemetry & /diagnostics"| Nav
  BLE -->|"MQTT 3.1.1 QoS-0"| Broker["MQTT Broker (patrol/health/#)"]
  Nav -->|"/cmd_vel & /patrol/status"| Base["Differential Drive Base"]
  Nav -->|"$BUZZ,1*CS"| Bridge
```

---

## Safety & Determinism Highlights

| Layer | Mechanism | Fail-Safe Behavior |
| :--- | :--- | :--- |
| **Edge MCU (ESP32)** | Local ultrasonic reflex (`< 0.20 m`) | Sounds buzzer immediately without waiting for host OS |
| **UART Link** | XOR checksum (`$...*XX`) + bounds check | Corrupted/out-of-range frames are dropped deterministically |
| **Sensor Fusion (C++)** | Conservative min-range in `base_link` | Ultrasonic overrides ToF blind spots (glass/dark surfaces) |
| **Navigation (C++)** | `EMERGENCY_STOP` state (`<= 0.25 m`) | Zeros `/cmd_vel` immediately and holds until clear |
| **Health Monitoring** | Clinical threshold evaluator | Flags `HEALTH_ALERT` on `SpO2 < 90%`, `Sys >= 140`, or `Dia >= 90` |

---

## Known Limitations (see [AUDIT.md](AUDIT.md))

Simulation (`sim:=true`) is complete and tested end-to-end. Hardware mode (`sim:=false`) is **partial**:

- `esp32_serial_bridge_node` and `v4l2_camera_node` use real devices, but **no base-driver node is included**: nothing consumes `/cmd_vel` or provides encoder odometry, so `patrol_controller_node` still synthesizes odom/TF from commanded velocity.
- `ble_gatt_mqtt_bridge` does **not yet read a live BLE peripheral** — it publishes synthetic vitals through the real GATT encode/decode path (it logs an error in hardware mode). The ESP32 firmware's BLE vitals are likewise synthetic placeholders, not measured physiology.
- Sensor fusion applies TF2 **x-offsets as scalar range corrections** (approximation), not full point transforms into `base_link`.
- A `HEALTH_ALERT` currently relabels the patrol state and sounds the buzzer; it does not stop the robot unless an obstacle is also detected.

---

## Packages & Firmware

- `src/patrol_msgs`: Custom ROS 2 interfaces (`HealthTelemetry.msg`, `FusedObstacle.msg`, `PatrolStatus.msg`).
- `src/patrol_vision`: C++17 Linux V4L2 `mmap` capture (`v4l2_camera_node`) + synthetic SIL generator.
- `src/patrol_sensors`: TF2 sensor fusion (`tof_ultrasonic_fusion_node`), ESP32 checksummed UART bridge (`esp32_serial_bridge_node`), and 2D room SIL simulator (`domestic_sensor_sim_node`).
- `src/patrol_navigation`: TF2 `odom -> base_link` spatial tracker, waypoint patrol loop, and reactive obstacle avoidance (`patrol_controller_node`).
- `src/patrol_ble_mqtt`: Bluetooth SIG GATT IEEE-11073 SFLOAT decoder + pure-Python MQTT 3.1.1 & ROS 2 bridge (`ble_gatt_mqtt_bridge`).
- `src/patrol_robot_bringup`: URDF (`base_link`, `tof_link`, `ultrasonic_link`, `camera_link`), YAML config, and `patrol_bringup.launch.py`.
- `firmware/esp32_patrol_node`: PlatformIO ESP32 firmware for HC-SR04 + Servo + Buzzer + BLE GATT server.

---

## Hardware Wiring (RPi3 IndraOS-Light + ESP32)

| Signal | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| HC-SR04 `TRIG` | `GPIO 5` | 3.3V logic out |
| HC-SR04 `ECHO` | `GPIO 18` | **Use 1kΩ / 2kΩ voltage divider (5V → 3.3V)** |
| Servo `PWM` | `GPIO 13` | Power servo from external 5V + common GND |
| Active Buzzer `+` | `GPIO 14` | Driven `HIGH` on `EMERGENCY_STOP` or `HEALTH_ALERT` |
| UART / Power | USB (`/dev/ttyUSB0`) | 115200 baud to RPi3 running IndraOS-Light |

---

## Build, Test & Launch (ROS 2 Jazzy)

```bash
cd ~/home-patrol-ble-robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Run all C++ (GTest) and Python (PyTest) unit/integration tests
colcon test --event-handlers console_direct+
colcon test-result --verbose

# Launch in Software-in-the-Loop (SIL) simulation
ros2 launch patrol_robot_bringup patrol_bringup.launch.py sim:=true

# Launch on real hardware (RPi3 IndraOS-Light + ESP32 + V4L2 camera + BLE)
ros2 launch patrol_robot_bringup patrol_bringup.launch.py sim:=false
```
