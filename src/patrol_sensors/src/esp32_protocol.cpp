#include "patrol_sensors/esp32_protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace patrol_sensors {

namespace {

uint8_t xor_checksum(const std::string& body) {
  uint8_t cs = 0;
  for (unsigned char c : body) {
    cs ^= c;
  }
  return cs;
}

}  // namespace

bool parse_esp32_ultrasonic_line(const std::string& line,
                                 Esp32UltrasonicSample& out) {
  if (line.size() < 8 || line[0] != '$') {
    return false;
  }
  const auto star = line.find('*');
  if (star == std::string::npos || star + 3 > line.size()) {
    return false;
  }
  const std::string body = line.substr(1, star - 1);
  const std::string cs_hex = line.substr(star + 1, 2);

  char* end_ptr = nullptr;
  const unsigned long expected_cs = std::strtoul(cs_hex.c_str(), &end_ptr, 16);
  if (end_ptr != cs_hex.c_str() + 2) {
    return false;
  }
  if (xor_checksum(body) != static_cast<uint8_t>(expected_cs)) {
    return false;
  }

  int angle = 0;
  float range = 0.0F;
  if (std::sscanf(body.c_str(), "US,%d,%f", &angle, &range) != 2) {
    return false;
  }
  // Note: comparisons against NaN are always false, so a "%f" parse of
  // "nan"/"inf" would slip past a plain range check; reject non-finite first.
  if (!std::isfinite(range) || angle < -90 || angle > 90 || range < 0.0F ||
      range > 10.0F) {
    return false;
  }
  out.angle_deg = angle;
  out.range_m = range;
  return true;
}

std::string format_esp32_buzzer_cmd(bool enable) {
  const std::string body = enable ? "BUZZ,1" : "BUZZ,0";
  char buf[24];
  std::snprintf(buf, sizeof(buf), "$%s*%02X\n", body.c_str(), xor_checksum(body));
  return std::string(buf);
}

}  // namespace patrol_sensors
