#pragma once

#include <cstdint>
#include <string>

namespace patrol_sensors {

struct Esp32UltrasonicSample {
  int angle_deg = 0;
  float range_m = 0.0F;
};

/**
 * @brief Parses checksummed ESP32 telemetry lines: "$US,<deg>,<m>*<CS>"
 */
bool parse_esp32_ultrasonic_line(const std::string& line,
                                 Esp32UltrasonicSample& out);

/**
 * @brief Formats checksummed buzzer command: "$BUZZ,<0|1>*<CS>\n"
 */
std::string format_esp32_buzzer_cmd(bool enable);

}  // namespace patrol_sensors
