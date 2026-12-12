#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace patrol_vision {

enum class PixelFormat {
  YUYV,
  MJPEG
};

struct V4L2Config {
  std::string device_path = "/dev/video0";
  uint32_t width = 640;
  uint32_t height = 480;
  uint32_t fps = 30;
  PixelFormat format = PixelFormat::YUYV;
  uint32_t buffer_count = 4;
};

/**
 * @brief RAII wrapper around Linux V4L2 mmap streaming capture.
 *
 * Also exposes a static YUYV-to-BGR8 decoder and synthetic frame generator
 * so vision pipelines can be unit-tested and run in headless simulation.
 */
class V4L2Capture {
public:
  V4L2Capture() = default;
  ~V4L2Capture();

  V4L2Capture(const V4L2Capture&) = delete;
  V4L2Capture& operator=(const V4L2Capture&) = delete;

  bool open(const V4L2Config& config, std::string& error_out);
  void close();
  bool is_open() const { return fd_ >= 0 && streaming_; }

  bool grab_frame(cv::Mat& bgr_frame, int timeout_ms, std::string& error_out);

  static bool decode_yuyv_to_bgr(const uint8_t* data, size_t bytes,
                                 uint32_t width, uint32_t height,
                                 cv::Mat& bgr_out);

  static cv::Mat generate_synthetic_frame(uint32_t width, uint32_t height,
                                          uint64_t frame_seq,
                                          const std::string& label);

private:
  struct MappedBuffer {
    void* start = nullptr;
    size_t length = 0;
  };

  int fd_ = -1;
  bool streaming_ = false;
  V4L2Config config_;
  std::vector<MappedBuffer> buffers_;
};

}  // namespace patrol_vision
