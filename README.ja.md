# Home Patrol & BLE Robot (ROS 2 Jazzy) — 家庭用見守り・自律巡回ロボット

[English](README.md) | 日本語

**ROS 2 Jazzy** を基盤とした、日本の介護・見守り（Domestic Care Robotics）向けの**自律巡回・生体テレメトリロボット**システムです。組込みシステムにおける**決定論的動作・フェイルセーフ設計・標準規格準拠**を重視して設計されています。

---

## 主な特徴と技術スタック

1. **異種センサ融合による安全制御（C++17 / ROS 2 TF2）**
   - 広指向角の**超音波センサ（HC-SR04）**と**ToF LiDAR**の計測値を `tf2_ros` で `base_link` 座標系へ変換・融合。
   - 光学式センサが見落としやすいガラス面や黒色物体を超音波で補完し、障害物回避（`AVOIDING`）および緊急停止（`EMERGENCY_STOP`, `<= 0.25 m`）を確実に実行します。

2. **低遅延エッジ映像ストリーミング（C++17 / Linux V4L2）**
   - `<linux/videodev2.h>` を用いたゼロコピー `mmap` キャプチャ（`YUYV` / `MJPEG` 対応）を RAII 設計で実装。実機カメラ未接続時はシミュレーション映像へ自動フォールバックします。

3. **医療標準 BLE GATT 生体テレメトリ → MQTT 連携**
   - Bluetooth SIG 標準プロファイル **Pulse Oximeter (`0x1822` / `0x2A5F`)** および **Blood Pressure (`0x1810` / `0x2A35`)** の **IEEE-11073 16-bit SFLOAT** バイナリをデコード。
   - **SpO2（血中酸素飽和度）** と **血圧（収縮期/拡張期）** を **MQTT 3.1.1**（`patrol/health/<id>/telemetry`）および ROS 2 `/health/telemetry` へリアルタイム配信し、異常値検出時は `HEALTH_ALERT` を発報します。

4. **実機エッジ構成（Raspberry Pi 3 IndraOS-Light + ESP32）**
   - **ESP32 ファームウェア**（PlatformIO）: サーボ掃引型超音波計測、XOR チェックサム付きシリアル通信（`$US,<deg>,<m>*<CS>`）、20cm 未満のローカル緊急ブザー反射、BLE GATT ペリフェラル機能を統合。
   - **Raspberry Pi 3 (IndraOS-Light)**: 軽量 aarch64 Linux 上で ROS 2 Jazzy ノード群を実行。

---

## フェイルセーフ設計（Safety & Reliability）

| レイヤ | 安全機構 | 異常時の挙動 |
| :--- | :--- | :--- |
| **ESP32 (MCU)** | ハードウェア近接反射 (`< 0.20 m`) | ホスト OS を待たずにブザーを即時鳴動 |
| **UART 通信** | XOR チェックサム (`$...*XX`) + 範囲検証 | 破損フレームを確実に破棄 |
| **センサ融合** | `base_link` 基準の保守的最小距離採用 | 死角・透過障害物を安全側で検知 |
| **自律走行制御** | `EMERGENCY_STOP` ステート (`<= 0.25 m`) | `/cmd_vel` を即時ゼロ出力し停止維持 |
| **生体監視** | 閾値判定 (`SpO2 < 90%`, 血圧異常) | `HEALTH_ALERT` 遷移および MQTT retain 通知 |

---

## 既知の制限事項（[AUDIT.md](AUDIT.md) 参照）

シミュレーション（`sim:=true`）は完全で、統合テスト済みです。実機モード（`sim:=false`）は**部分的**です。

- `esp32_serial_bridge_node` と `v4l2_camera_node` は実デバイスを使用しますが、**ベースドライバ（`/cmd_vel` の消費・エンコーダオドメトリ提供）ノードは含まれていません**。そのため `patrol_controller_node` は実機モードでも指令速度からオドメトリ/TF を合成します。
- `ble_gatt_mqtt_bridge` は**まだ実 BLE ペリフェラルを読み取っていません**。実際の GATT エンコード/デコード経路を通じて合成バイタルを配信します（実機モードではエラーログを出力）。ESP32 ファームウェアの BLE バイタルも合成プレースホルダであり、実測生理データではありません。
- センサ融合は TF2 の **x オフセットを距離へのスカラー補正として適用**する近似であり、点群の完全な `base_link` 変換ではありません。
- `HEALTH_ALERT` は現在、巡回状態のラベル変更とブザー鳴動のみを行い、障害物が同時に検知されない限りロボットを停止させません。

---

## ビルド・テスト・起動手順（ROS 2 Jazzy）

```bash
cd ~/home-patrol-ble-robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 単体・結合テストの実行（C++ GTest + Python PyTest）
colcon test --event-handlers console_direct+
colcon test-result --verbose

# SIL シミュレーションモードで起動
ros2 launch patrol_robot_bringup patrol_bringup.launch.py sim:=true

# 実機ハードウェアモードで起動（RPi3 + ESP32 + V4L2 + BLE）
ros2 launch patrol_robot_bringup patrol_bringup.launch.py sim:=false
```
