#include <gtest/gtest.h>
#include <vector>

#include "patrol_vision/v4l2_capture.hpp"

TEST(V4L2CaptureTest, SyntheticFrameHasExpectedDimensions) {
  const auto frame = patrol_vision::V4L2Capture::generate_synthetic_frame(
      320, 240, 42, "TEST");
  ASSERT_FALSE(frame.empty());
  EXPECT_EQ(frame.cols, 320);
  EXPECT_EQ(frame.rows, 240);
  EXPECT_EQ(frame.channels(), 3);
}

TEST(V4L2CaptureTest, DecodeYuyvToBgrProducesValidMat) {
  const uint32_t w = 16;
  const uint32_t h = 12;
  std::vector<uint8_t> yuyv(w * h * 2, 128);
  cv::Mat bgr;
  EXPECT_TRUE(patrol_vision::V4L2Capture::decode_yuyv_to_bgr(
      yuyv.data(), yuyv.size(), w, h, bgr));
  EXPECT_EQ(bgr.cols, 16);
  EXPECT_EQ(bgr.rows, 12);
  EXPECT_EQ(bgr.channels(), 3);
}

TEST(V4L2CaptureTest, DecodeYuyvRejectsShortBuffer) {
  std::vector<uint8_t> yuyv(10, 0);
  cv::Mat bgr;
  EXPECT_FALSE(patrol_vision::V4L2Capture::decode_yuyv_to_bgr(
      yuyv.data(), yuyv.size(), 16, 12, bgr));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
