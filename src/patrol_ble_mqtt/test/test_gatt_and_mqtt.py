import math
import socket
import threading

from patrol_ble_mqtt.gatt_parser import (
    decode_blood_pressure,
    decode_plx_continuous,
    decode_sfloat16,
    encode_blood_pressure,
    encode_plx_continuous,
    evaluate_health_alerts,
)
from patrol_ble_mqtt.mqtt_client import SimpleMqttPublisher


def test_plx_gatt_roundtrip():
    raw = encode_plx_continuous(96.0, 72.0)
    spo2, hr = decode_plx_continuous(raw)
    assert round(spo2) == 96
    assert round(hr) == 72


def test_bp_gatt_roundtrip():
    raw = encode_blood_pressure(122.0, 80.0, 94.0)
    sys_v, dia_v, map_v = decode_blood_pressure(raw)
    assert round(sys_v) == 122
    assert round(dia_v) == 80
    assert round(map_v) == 94


def test_sfloat16_special_values():
    # IEEE-11073 SFLOAT specials: NaN / +Inf / NRes / -Inf
    assert math.isnan(decode_sfloat16(0x07FF))
    assert decode_sfloat16(0x07FE) == float("inf")
    assert math.isnan(decode_sfloat16(0x0800))


def test_alert_evaluation():
    alert, reason = evaluate_health_alerts(87, 150, 95)
    assert alert is True
    assert "LOW_SPO2" in reason
    assert "HIGH_SYSTOLIC" in reason
    assert "HIGH_DIASTOLIC" in reason

    ok, ok_reason = evaluate_health_alerts(98, 118, 76)
    assert ok is False
    assert ok_reason == ""


def test_mqtt_publisher_sends_valid_connect_and_publish():
    received = []

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def broker_stub():
        conn, _ = srv.accept()
        with conn:
            connect_pkt = conn.recv(1024)
            received.append(connect_pkt)
            conn.sendall(b"\x20\x02\x00\x00")  # CONNACK return code 0
            pub_pkt = conn.recv(1024)
            received.append(pub_pkt)
        srv.close()

    t = threading.Thread(target=broker_stub, daemon=True)
    t.start()

    client = SimpleMqttPublisher("127.0.0.1", port, "test_patrol")
    assert client.connect(timeout_s=1.0) is True
    assert client.publish("patrol/health/band01/telemetry", '{"spo2_percent":97}') is True
    client.close()
    t.join(timeout=2.0)

    assert len(received) == 2
    assert received[0][0] == 0x10  # CONNECT
    assert b"MQTT" in received[0]
    assert (received[1][0] & 0xF0) == 0x30  # PUBLISH
    assert b"patrol/health/band01/telemetry" in received[1]
    assert b'{"spo2_percent":97}' in received[1]
