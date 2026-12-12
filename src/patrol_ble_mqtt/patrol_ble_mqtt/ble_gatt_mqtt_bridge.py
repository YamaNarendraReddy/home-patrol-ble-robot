"""ROS 2 node bridging BLE GATT health telemetry (SpO2/BP) to MQTT & ROS 2."""

import json
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from patrol_msgs.msg import HealthTelemetry
from patrol_ble_mqtt.gatt_parser import (
    AlertThresholds,
    decode_blood_pressure,
    decode_plx_continuous,
    encode_blood_pressure,
    encode_plx_continuous,
    evaluate_health_alerts,
)
from patrol_ble_mqtt.mqtt_client import SimpleMqttPublisher


class BleGattMqttBridge(Node):
    """Subscribes to BLE GATT SpO2/BP characteristics and forwards to MQTT + ROS 2."""

    def __init__(self) -> None:
        super().__init__("ble_gatt_mqtt_bridge")

        self.declare_parameter("simulation_mode", True)
        self.declare_parameter("device_id", "care_band_01")
        self.declare_parameter("mqtt_host", "127.0.0.1")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("mqtt_topic_prefix", "patrol/health")
        self.declare_parameter("publish_rate_hz", 1.0)
        self.declare_parameter("min_spo2_percent", 90)
        self.declare_parameter("max_systolic_mmhg", 140)
        self.declare_parameter("max_diastolic_mmhg", 90)

        self.simulation_mode = bool(self.get_parameter("simulation_mode").value)
        self.device_id = str(self.get_parameter("device_id").value)
        mqtt_host = str(self.get_parameter("mqtt_host").value)
        mqtt_port = int(self.get_parameter("mqtt_port").value)
        self.topic_prefix = str(self.get_parameter("mqtt_topic_prefix").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self.thresholds = AlertThresholds(
            min_spo2_percent=int(self.get_parameter("min_spo2_percent").value),
            max_systolic_mmhg=int(self.get_parameter("max_systolic_mmhg").value),
            max_diastolic_mmhg=int(self.get_parameter("max_diastolic_mmhg").value),
        )

        self.mqtt = SimpleMqttPublisher(
            host=mqtt_host, port=mqtt_port, client_id=f"patrol_{self.device_id}"
        )
        self._mqtt_warned = False

        self.health_pub = self.create_publisher(HealthTelemetry, "/health/telemetry", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        if not self.simulation_mode:
            try:
                import bleak  # noqa: F401
                self.get_logger().info("Bleak available; ready for BLE GATT peripheral")
            except ImportError:
                self.get_logger().warn(
                    "bleak not installed; falling back to GATT simulation mode"
                )
                self.simulation_mode = True

        if not self.simulation_mode:
            # Honesty guard (see AUDIT.md): no live BLE peripheral is read
            # yet, so _on_timer publishes synthetic vitals even in
            # "hardware" mode. Never present these as patient data.
            self.get_logger().error(
                "Real BLE GATT acquisition is NOT implemented yet; "
                "publishing SYNTHETIC vitals. Do not use for care decisions."
            )

        self._tick = 0
        period = 1.0 / max(rate_hz, 0.2)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f"BLE GATT -> MQTT bridge started (sim={self.simulation_mode}, "
            f"mqtt={mqtt_host}:{mqtt_port}, prefix={self.topic_prefix})"
        )

    def _on_timer(self) -> None:
        # Generate realistic GATT binary payloads and decode through gatt_parser
        t = self._tick * 0.25
        spo2_raw = 97.0 - 2.0 * max(0.0, math.sin(t * 0.4))
        hr_raw = 74.0 + 6.0 * math.sin(t * 0.6)
        sys_raw = 118.0 + 8.0 * math.sin(t * 0.25)
        dia_raw = 76.0 + 4.0 * math.cos(t * 0.25)

        plx_bytes = encode_plx_continuous(spo2_raw, hr_raw)
        bp_bytes = encode_blood_pressure(sys_raw, dia_raw, (sys_raw + 2.0 * dia_raw) / 3.0)

        spo2, hr = decode_plx_continuous(plx_bytes)
        sys_mmhg, dia_mmhg, _map_mmhg = decode_blood_pressure(bp_bytes)

        spo2_int = int(round(spo2))
        hr_int = int(round(hr))
        sys_int = int(round(sys_mmhg))
        dia_int = int(round(dia_mmhg))
        battery = max(15.0, 98.0 - (self._tick % 200) * 0.1)

        alert_triggered, alert_reason = evaluate_health_alerts(
            spo2_int, sys_int, dia_int, self.thresholds
        )

        msg = HealthTelemetry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.device_id = self.device_id
        msg.spo2_percent = spo2_int
        msg.heart_rate_bpm = hr_int
        msg.systolic_mmhg = sys_int
        msg.diastolic_mmhg = dia_int
        msg.battery_percent = float(battery)
        msg.alert_triggered = alert_triggered
        msg.alert_reason = alert_reason
        self.health_pub.publish(msg)

        payload = json.dumps(
            {
                "device_id": self.device_id,
                "timestamp": time.time(),
                "spo2_percent": spo2_int,
                "heart_rate_bpm": hr_int,
                "bp_systolic_mmhg": sys_int,
                "bp_diastolic_mmhg": dia_int,
                "battery_percent": round(battery, 1),
                "alert_triggered": alert_triggered,
                "alert_reason": alert_reason,
            }
        )

        mqtt_ok = self.mqtt.publish(
            f"{self.topic_prefix}/{self.device_id}/telemetry", payload
        )
        if alert_triggered:
            self.mqtt.publish(
                f"{self.topic_prefix}/{self.device_id}/alert", payload, retain=True
            )
        if not mqtt_ok and not self._mqtt_warned:
            self.get_logger().info(
                "MQTT broker not reachable on configured host/port; publishing ROS 2 topics only"
            )
            self._mqtt_warned = True

        diag = DiagnosticArray()
        diag.header = msg.header
        st = DiagnosticStatus()
        st.name = f"ble_gatt/{self.device_id}"
        st.level = DiagnosticStatus.WARN if alert_triggered else DiagnosticStatus.OK
        st.message = alert_reason if alert_triggered else "Vitals nominal"
        st.values = [
            KeyValue(key="spo2_percent", value=str(spo2_int)),
            KeyValue(key="bp_mmhg", value=f"{sys_int}/{dia_int}"),
            KeyValue(key="mqtt_connected", value=str(mqtt_ok).lower()),
        ]
        diag.status.append(st)
        self.diag_pub.publish(diag)

        self._tick += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BleGattMqttBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.mqtt.close()
        node.destroy_node()
        rclpy.shutdown()
