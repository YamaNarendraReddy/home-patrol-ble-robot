/**
 * @file main.cpp
 * @brief ESP32 Edge Node for Home Patrol & BLE Robot
 *
 * Responsibilities:
 *  1. Sweeps SG90/MG90S servo (-45 deg to +45 deg) with HC-SR04 ultrasonic
 *     sensor and streams checksummed telemetry ($US,<deg>,<m>*<CS>) over UART.
 *  2. Drives active buzzer on emergency-stop / health-alert commands from RPi3
 *     ($BUZZ,<0|1>*<CS>) with a 2.5s communication watchdog fail-safe.
 *  3. Advertises standard Bluetooth SIG GATT Health Services:
 *       - 0x1822 Pulse Oximeter Service (0x2A5F PLX Continuous: SpO2 & HR)
 *       - 0x1810 Blood Pressure Service (0x2A35 BP Measurement: Sys/Dia/MAP)
 */

#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <ESP32Servo.h>

// Pin Assignments (ESP32 DevKit v1)
constexpr int PIN_TRIG = 5;
constexpr int PIN_ECHO = 18;    // IMPORTANT: Use 1k/2k voltage divider (5V -> 3.3V)
constexpr int PIN_SERVO = 13;
constexpr int PIN_BUZZER = 14;

// Standard Bluetooth SIG GATT UUIDs
#define PLX_SERVICE_UUID "00001822-0000-1000-8000-00805f9b34fb"
#define PLX_CONT_CHAR_UUID "00002a5f-0000-1000-8000-00805f9b34fb"
#define BP_SERVICE_UUID "00001810-0000-1000-8000-00805f9b34fb"
#define BP_MEAS_CHAR_UUID "00002a35-0000-1000-8000-00805f9b34fb"

Servo scan_servo;
BLECharacteristic* plx_char = nullptr;
BLECharacteristic* bp_char = nullptr;
bool ble_connected = false;

class PatrolBleCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { ble_connected = true; }
  void onDisconnect(BLEServer* srv) override {
    ble_connected = false;
    srv->getAdvertising()->start();
  }
};

uint16_t encode_sfloat16(float value) {
  int16_t mantissa = static_cast<int16_t>(roundf(value));
  return static_cast<uint16_t>(mantissa & 0x0FFF);
}

uint8_t xor_checksum(const char* s) {
  uint8_t cs = 0;
  for (size_t i = 0; s[i] != '\0'; ++i) {
    cs ^= static_cast<uint8_t>(s[i]);
  }
  return cs;
}

float measure_ultrasonic_m() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  const unsigned long dur = pulseIn(PIN_ECHO, HIGH, 25000UL);  // ~4.2m timeout
  if (dur == 0) {
    return 4.00f;
  }
  const float dist_m = (static_cast<float>(dur) * 0.000343f) * 0.5f;
  return constrain(dist_m, 0.02f, 4.00f);
}

// Verifies "$BODY*XX" where XX is the 2-digit hex XOR checksum of BODY.
bool verify_xor_checksum(const char* line) {
  const char* star = strchr(line, '*');
  if (star == nullptr || star[1] == '\0' || star[2] == '\0') {
    return false;
  }
  auto hexval = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  };
  const int hi = hexval(star[1]);
  const int lo = hexval(star[2]);
  if (hi < 0 || lo < 0) {
    return false;
  }
  uint8_t cs = 0;
  for (const char* p = line + 1; p < star; ++p) {
    cs ^= static_cast<uint8_t>(*p);
  }
  return cs == static_cast<uint8_t>((hi << 4) | lo);
}

void process_serial_commands(bool& buzzer_on, unsigned long& last_cmd_ms) {
  static char buf[64];
  static size_t idx = 0;

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      buf[idx] = '\0';
      if (idx > 6 && strncmp(buf, "$BUZZ,", 6) == 0 && verify_xor_checksum(buf)) {
        buzzer_on = (buf[6] == '1');
        last_cmd_ms = millis();
      }
      idx = 0;
    } else if (idx + 1 < sizeof(buf)) {
      buf[idx++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  scan_servo.setPeriodHertz(50);
  scan_servo.attach(PIN_SERVO, 500, 2400);
  scan_servo.write(90);

  BLEDevice::init("PatrolCareBand_01");
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new PatrolBleCallbacks());

  BLEService* plx_srv = srv->createService(PLX_SERVICE_UUID);
  plx_char = plx_srv->createCharacteristic(
      PLX_CONT_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  plx_char->addDescriptor(new BLE2902());
  plx_srv->start();

  BLEService* bp_srv = srv->createService(BP_SERVICE_UUID);
  bp_char = bp_srv->createCharacteristic(
      BP_MEAS_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  bp_char->addDescriptor(new BLE2902());
  bp_srv->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(PLX_SERVICE_UUID);
  adv->addServiceUUID(BP_SERVICE_UUID);
  adv->start();
}

void loop() {
  static int angle_deg = -45;
  static int step_deg = 15;
  static unsigned long last_scan_ms = 0;
  static unsigned long last_ble_ms = 0;
  static unsigned long last_cmd_ms = 0;
  static bool buzzer_on = false;

  const unsigned long now_ms = millis();
  process_serial_commands(buzzer_on, last_cmd_ms);

  // Servo sweep + HC-SR04 telemetry at ~16 Hz
  if (now_ms - last_scan_ms >= 60) {
    last_scan_ms = now_ms;
    scan_servo.write(90 + angle_deg);
    const float range_m = measure_ultrasonic_m();

    char body[48];
    snprintf(body, sizeof(body), "US,%d,%.3f", angle_deg, range_m);
    const uint8_t cs = xor_checksum(body);
    Serial.printf("$%s*%02X\n", body, cs);

    // Communication watchdog: if the host stops sending $BUZZ commands for
    // 2.5 s, drop the host-requested buzzer state (fail-safe off; the local
    // < 0.20 m reflex below remains active regardless of the host).
    if (buzzer_on && last_cmd_ms != 0 && (now_ms - last_cmd_ms > 2500UL)) {
      buzzer_on = false;
    }

    // Local hardware safety reflex: immediate buzzer if < 0.20 m
    const bool local_estop = (range_m < 0.20f);
    digitalWrite(PIN_BUZZER, (buzzer_on || local_estop) ? HIGH : LOW);

    angle_deg += step_deg;
    if (angle_deg >= 45 || angle_deg <= -45) {
      step_deg = -step_deg;
    }
  }

  // BLE GATT Health Telemetry notify at 1 Hz
  if (ble_connected && (now_ms - last_ble_ms >= 1000)) {
    last_ble_ms = now_ms;
    const float t = static_cast<float>(now_ms) * 0.001f;
    const uint16_t spo2_sf = encode_sfloat16(97.0f - max(0.0f, sinf(t * 0.3f) * 2.0f));
    const uint16_t hr_sf = encode_sfloat16(75.0f + sinf(t * 0.5f) * 5.0f);

    uint8_t plx_pkt[5] = {
        0x00,
        static_cast<uint8_t>(spo2_sf & 0xFF), static_cast<uint8_t>(spo2_sf >> 8),
        static_cast<uint8_t>(hr_sf & 0xFF), static_cast<uint8_t>(hr_sf >> 8),
    };
    plx_char->setValue(plx_pkt, sizeof(plx_pkt));
    plx_char->notify();

    const uint16_t sys_sf = encode_sfloat16(120.0f);
    const uint16_t dia_sf = encode_sfloat16(78.0f);
    const uint16_t map_sf = encode_sfloat16(92.0f);
    uint8_t bp_pkt[7] = {
        0x00,
        static_cast<uint8_t>(sys_sf & 0xFF), static_cast<uint8_t>(sys_sf >> 8),
        static_cast<uint8_t>(dia_sf & 0xFF), static_cast<uint8_t>(dia_sf >> 8),
        static_cast<uint8_t>(map_sf & 0xFF), static_cast<uint8_t>(map_sf >> 8),
    };
    bp_char->setValue(bp_pkt, sizeof(bp_pkt));
    bp_char->notify();
  }
}
