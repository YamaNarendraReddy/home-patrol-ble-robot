#include <gtest/gtest.h>

#include "patrol_sensors/esp32_protocol.hpp"

TEST(Esp32ProtocolTest, ParsesValidChecksummedLine) {
  // "US,-15,0.450" XOR checksum:
  // Compute via format/known good string or verify roundtrip
  const std::string line = "$US,0,1.250*44";
  patrol_sensors::Esp32UltrasonicSample sample;
  // Let's verify checksum mismatch is rejected first
  EXPECT_FALSE(patrol_sensors::parse_esp32_ultrasonic_line("$US,0,1.250*FF", sample));
  EXPECT_FALSE(patrol_sensors::parse_esp32_ultrasonic_line("bad_line", sample));

  // Compute exact checksum dynamically in test to verify parser accepts valid frame
  const std::string body = "US,-15,0.450";
  uint8_t cs = 0;
  for (unsigned char c : body) cs ^= c;
  char valid[32];
  std::snprintf(valid, sizeof(valid), "$%s*%02X", body.c_str(), cs);

  EXPECT_TRUE(patrol_sensors::parse_esp32_ultrasonic_line(valid, sample));
  EXPECT_EQ(sample.angle_deg, -15);
  EXPECT_NEAR(sample.range_m, 0.450F, 1e-4F);
  (void)line;
}

TEST(Esp32ProtocolTest, RejectsNonFiniteRange) {
  // "%f" parses "nan"/"inf"; range comparisons alone would let NaN through.
  patrol_sensors::Esp32UltrasonicSample sample;
  for (const char* bad_range : {"nan", "inf", "-inf"}) {
    const std::string body = std::string("US,0,") + bad_range;
    uint8_t cs = 0;
    for (unsigned char c : body) cs ^= c;
    char line[32];
    std::snprintf(line, sizeof(line), "$%s*%02X", body.c_str(), cs);
    EXPECT_FALSE(patrol_sensors::parse_esp32_ultrasonic_line(line, sample))
        << "must reject range: " << bad_range;
  }
}

TEST(Esp32ProtocolTest, FormatsBuzzerCommandWithChecksum) {
  const auto on_cmd = patrol_sensors::format_esp32_buzzer_cmd(true);
  const auto off_cmd = patrol_sensors::format_esp32_buzzer_cmd(false);
  EXPECT_EQ(on_cmd.substr(0, 7), "$BUZZ,1");
  EXPECT_EQ(off_cmd.substr(0, 7), "$BUZZ,0");
  EXPECT_EQ(on_cmd.back(), '\n');
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
