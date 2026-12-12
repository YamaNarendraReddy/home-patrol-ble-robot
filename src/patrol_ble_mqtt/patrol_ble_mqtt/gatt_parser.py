"""Bluetooth SIG GATT UUIDs and IEEE-11073 SFLOAT decoders for SpO2 & BP."""

import struct
from dataclasses import dataclass
from typing import Tuple

# Standard Bluetooth SIG GATT UUIDs (16-bit expanded to 128-bit base)
PLX_SERVICE_UUID = "00001822-0000-1000-8000-00805f9b34fb"
PLX_CONTINUOUS_CHAR_UUID = "00002a5f-0000-1000-8000-00805f9b34fb"
BLOOD_PRESSURE_SERVICE_UUID = "00001810-0000-1000-8000-00805f9b34fb"
BLOOD_PRESSURE_MEAS_CHAR_UUID = "00002a35-0000-1000-8000-00805f9b34fb"
BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
BATTERY_LEVEL_CHAR_UUID = "00002a19-0000-1000-8000-00805f9b34fb"


def decode_sfloat16(raw: int) -> float:
    """Decode an IEEE-11073 16-bit SFLOAT (4-bit signed exp, 12-bit signed mantissa)."""
    mantissa = raw & 0x0FFF
    if mantissa >= 0x0800:
        mantissa -= 0x1000
    exponent = (raw >> 12) & 0x0F
    if exponent >= 0x08:
        exponent -= 0x10
    if raw == 0x07FE:
        return float("inf")
    if raw == 0x07FF or raw == 0x0800 or raw == 0x0802:
        return float("nan")
    return float(mantissa) * (10.0 ** exponent)


def encode_sfloat16(value: float, exponent: int = 0) -> int:
    """Encode a float into IEEE-11073 16-bit SFLOAT with fixed exponent."""
    mantissa = int(round(value / (10.0 ** exponent)))
    mantissa &= 0x0FFF
    exp_nibble = exponent & 0x0F
    return (exp_nibble << 12) | mantissa


def encode_plx_continuous(spo2_percent: float, pulse_bpm: float) -> bytes:
    """Encode GATT 0x2A5F PLX Continuous Measurement (flags=0x00, SpO2, PR)."""
    flags = 0x00
    spo2_sf = encode_sfloat16(spo2_percent, exponent=0)
    pr_sf = encode_sfloat16(pulse_bpm, exponent=0)
    return struct.pack("<BHH", flags, spo2_sf, pr_sf)


def decode_plx_continuous(payload: bytes) -> Tuple[float, float]:
    """Decode GATT 0x2A5F PLX Continuous Measurement -> (spo2_percent, pulse_bpm)."""
    if len(payload) < 5:
        raise ValueError(f"PLX payload too short: {len(payload)} bytes")
    _flags, spo2_sf, pr_sf = struct.unpack_from("<BHH", payload, 0)
    return decode_sfloat16(spo2_sf), decode_sfloat16(pr_sf)


def encode_blood_pressure(systolic_mmhg: float, diastolic_mmhg: float, map_mmhg: float) -> bytes:
    """Encode GATT 0x2A35 Blood Pressure Measurement (units=mmHg, flags=0x00)."""
    flags = 0x00
    sys_sf = encode_sfloat16(systolic_mmhg, exponent=0)
    dia_sf = encode_sfloat16(diastolic_mmhg, exponent=0)
    map_sf = encode_sfloat16(map_mmhg, exponent=0)
    return struct.pack("<BHHH", flags, sys_sf, dia_sf, map_sf)


def decode_blood_pressure(payload: bytes) -> Tuple[float, float, float]:
    """Decode GATT 0x2A35 Blood Pressure Measurement -> (systolic, diastolic, map)."""
    if len(payload) < 7:
        raise ValueError(f"BP payload too short: {len(payload)} bytes")
    flags, sys_sf, dia_sf, map_sf = struct.unpack_from("<BHHH", payload, 0)
    kpa_to_mmhg = 7.50062 if (flags & 0x01) else 1.0
    return (
        decode_sfloat16(sys_sf) * kpa_to_mmhg,
        decode_sfloat16(dia_sf) * kpa_to_mmhg,
        decode_sfloat16(map_sf) * kpa_to_mmhg,
    )


@dataclass(frozen=True)
class AlertThresholds:
    min_spo2_percent: int = 90
    max_systolic_mmhg: int = 140
    min_systolic_mmhg: int = 90
    max_diastolic_mmhg: int = 90


def evaluate_health_alerts(
    spo2_percent: int,
    systolic_mmhg: int,
    diastolic_mmhg: int,
    thresholds: AlertThresholds = AlertThresholds(),
) -> Tuple[bool, str]:
    """Evaluate domestic care thresholds and return (alert_triggered, reason)."""
    reasons = []
    if spo2_percent < thresholds.min_spo2_percent:
        reasons.append(f"LOW_SPO2({spo2_percent}%)")
    if systolic_mmhg >= thresholds.max_systolic_mmhg:
        reasons.append(f"HIGH_SYSTOLIC({systolic_mmhg}mmHg)")
    elif systolic_mmhg <= thresholds.min_systolic_mmhg:
        reasons.append(f"LOW_SYSTOLIC({systolic_mmhg}mmHg)")
    if diastolic_mmhg >= thresholds.max_diastolic_mmhg:
        reasons.append(f"HIGH_DIASTOLIC({diastolic_mmhg}mmHg)")
    return (len(reasons) > 0, ", ".join(reasons))
