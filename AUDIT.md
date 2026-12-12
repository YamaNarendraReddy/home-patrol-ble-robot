# Audit — Home Patrol & BLE Robot (2026-12-12)

Scope: all source in `src/` (6 ROS 2 Jazzy packages, ~2,600 lines) and
`firmware/esp32_patrol_node/`, plus launch/config/URDF and both READMEs.
Method: full manual code review, secrets scan (none found), fresh
`colcon build` + `colcon test` in the `ros2-jazzy` distrobox, live SIL
simulation including a negative (kill-the-fusion-node) test, and a
PlatformIO firmware build.

## Fixed in this commit

| # | Severity | Finding | Fix |
|---|----------|---------|-----|
| F1 | **High** | Stale sensor data never expired: if the ultrasonic/ToF publisher (or fusion) died, the last — possibly "all clear" — ranges were republished forever and the robot drove blind. | Fusion treats readings older than 0.5 s as absent; controller forces `EMERGENCY_STOP` on missing/stale `/patrol/obstacle`. Verified live (below). |
| F2 | **High** | ESP32 firmware accepted `$BUZZ,` commands with **no XOR checksum verification**, despite the documented checksummed protocol. | `verify_xor_checksum()` on the firmware side. |
| F3 | **High** | Firmware header claimed a 2.5 s communication watchdog; `last_cmd_ms` was written but never read, so a host-requested buzzer latched on forever. | Watchdog now clears host buzzer state after 2.5 s without a valid command; the local `< 0.20 m` reflex remains independent. |
| F4 | Medium | ESP32 parser: `sscanf("%f")` parses `nan`/`inf`, and NaN comparisons are always false, so non-finite ranges passed the bounds check. | `std::isfinite()` reject + regression test. |
| F5 | Medium | `V4L2Capture::grab_frame` used `buf.index`/`buf.bytesused` unchecked against the mmap table — out-of-bounds read/copy if a driver misbehaves. | Index and length bounds checks before decode/queue. |
| F6 | Medium | `esp32_serial_bridge_node` opened the serial port once in its constructor; a late/hot-plugged ESP32 never connected. | 1 Hz reopen retry in the poll timer. |
| F7 | Medium | `ble_gatt_mqtt_bridge` published synthetic vitals through the GATT encode/decode path even with `sim:=false`, with no indication. | Loud `ERROR` log in hardware mode: synthetic data must never be presented as patient data. |
| F8 | Low | `SimpleMqttPublisher`: blocking `sendall` with no socket timeout could hang the ROS timer on a dead broker. | `settimeout(2.0)` after CONNECT. |
| F9 | Low | IEEE-11073 SFLOAT decoder missed the `0x07FE` (+∞) special value. | Added (+ test). `AlertThresholds` made `frozen`. |
| F10 | Low | Repo hygiene: no git repo, no `.gitignore` (100 MB `build/` + `install/`/`log/` untracked), no `LICENSE` despite Apache-2.0 in every `package.xml`; bringup missing `tf2_ros` exec depend (for `static_transform_publisher`). | Initialised git, added `.gitignore`, vendored Apache-2.0 `LICENSE`, added the dependency. |

## Residual limitations / risks (documented, not fixed)

- **Hardware mode is incomplete.** No base-driver node consumes `/cmd_vel`
  or provides encoder odometry — `patrol_controller_node` synthesizes
  odom/TF from commanded velocity in both modes. There is no live BLE
  GATT client (`bleak` is only import-checked); the bridge and the ESP32
  firmware both emit **synthetic** vitals. Do not hook this up to a real
  care scenario until real acquisition exists.
- **Fusion is an approximation.** TF2 is used only to read each sensor's
  x-offset (mutating the fusion config from callbacks); ranges get scalar
  corrections rather than a full point transform into `base_link`. URDF
  offsets and code defaults are two sources of truth.
- **ESP32 loop is not truly non-blocking.** `pulseIn()` blocks up to 25 ms
  per sweep (~16 Hz). Fine for a buzzer reflex, but the README's
  "non-blocking" wording overstates it. Firmware flash is at **84.3%** —
  little headroom for growth (mostly Arduino BLE).
- **`HEALTH_ALERT` does not stop patrol.** It relabels state and sounds
  the buzzer; motion only stops on obstacle/`EMERGENCY_STOP`. Needs a
  product/clinical decision.
- **Serial bridge double-counts one sensor.** On hardware it synthesizes
  `/tof/scan` sectors from the same HC-SR04 sweep, so fusion's
  `source_mask` bits 0 and 1 are not independent measurements there.
- **MQTT is plaintext + anonymous** (`127.0.0.1:1883` default). The
  hand-rolled client reads CONNACK with a single `recv(4)` and sends no
  PINGREQ keepalive (masked by the 1 Hz publish). The PLX parser assumes
  the `flags=0x00` layout and ignores `Flags`-field variations real
  devices may send.
- **BLE health characteristics are unauthenticated** (no bonding/pairing
  in firmware) — privacy consideration for real deployments.
- Minor: camera node declares `image_transport` but publishes plain
  `sensor_msgs/Image`; no `fps` validation (0 ms timer if fps > 1000);
  planner unbounded-yaw `normalize_angle` loop and single-waypoint edge
  case; URDF links have no visual/inertial elements and `camera_link`
  lacks the optical-frame rotation; maintainer emails in `package.xml`
  are `example.com` placeholders; no CI/lint enforcement.

## Verification (2026-12-12, `ros2-jazzy` distrobox)

```
colcon build --symlink-install   # 6 packages OK
colcon test                      # 21 tests, 0 errors, 0 failures (was 19; +2 regression tests)
pio run -d firmware/esp32_patrol_node
                               # SUCCESS — Flash 84.3%, RAM 12.7%
```

Live SIL smoke test (`sim:=true`, ~10 s): `/patrol/status` reported
`PATROL` with 1.72 m travelled; `/patrol/obstacle` detected furniture on
approach. Negative test: killing only `tof_ultrasonic_fusion_node`
flipped `/patrol/status` to `EMERGENCY_STOP` within seconds (previously
it would have kept the frozen last obstacle state). Secrets scan
(password/token/key patterns over `src/` + `firmware/`): clean.
