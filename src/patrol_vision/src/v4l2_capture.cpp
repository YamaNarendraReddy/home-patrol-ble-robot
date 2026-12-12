#include "patrol_vision/v4l2_capture.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <unistd.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace patrol_vision {

namespace {

int xioctl(int fd, unsigned long request, void* arg) {
  int r = 0;
  do {
    r = ioctl(fd, request, arg);
  } while (r == -1 && errno == EINTR);
  return r;
}

}  // namespace

V4L2Capture::~V4L2Capture() {
  close();
}

bool V4L2Capture::open(const V4L2Config& config, std::string& error_out) {
  close();
  config_ = config;

  fd_ = ::open(config_.device_path.c_str(), O_RDWR | O_NONBLOCK, 0);
  if (fd_ < 0) {
    error_out = "Failed to open " + config_.device_path + ": " + std::strerror(errno);
    return false;
  }

  v4l2_capability cap{};
  if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
    error_out = "VIDIOC_QUERYCAP failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }
  if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) ||
      !(cap.capabilities & V4L2_CAP_STREAMING)) {
    error_out = "Device does not support V4L2 video capture + mmap streaming";
    close();
    return false;
  }

  v4l2_format fmt{};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width = config_.width;
  fmt.fmt.pix.height = config_.height;
  fmt.fmt.pix.pixelformat = (config_.format == PixelFormat::MJPEG)
                                ? V4L2_PIX_FMT_MJPEG
                                : V4L2_PIX_FMT_YUYV;
  fmt.fmt.pix.field = V4L2_FIELD_ANY;

  if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
    error_out = "VIDIOC_S_FMT failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }
  config_.width = fmt.fmt.pix.width;
  config_.height = fmt.fmt.pix.height;

  v4l2_streamparm parm{};
  parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  parm.parm.capture.timeperframe.numerator = 1;
  parm.parm.capture.timeperframe.denominator = config_.fps > 0 ? config_.fps : 30;
  xioctl(fd_, VIDIOC_S_PARM, &parm);

  v4l2_requestbuffers req{};
  req.count = config_.buffer_count;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
    error_out = "VIDIOC_REQBUFS failed";
    close();
    return false;
  }

  buffers_.resize(req.count);
  for (uint32_t i = 0; i < req.count; ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
      error_out = "VIDIOC_QUERYBUF failed";
      close();
      return false;
    }

    void* ptr = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                       fd_, buf.m.offset);
    if (ptr == MAP_FAILED) {
      error_out = "mmap failed";
      close();
      return false;
    }
    buffers_[i] = {ptr, buf.length};

    if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
      error_out = "VIDIOC_QBUF failed";
      close();
      return false;
    }
  }

  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
    error_out = "VIDIOC_STREAMON failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  streaming_ = true;
  return true;
}

void V4L2Capture::close() {
  if (fd_ >= 0 && streaming_) {
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    xioctl(fd_, VIDIOC_STREAMOFF, &type);
  }
  streaming_ = false;

  for (auto& b : buffers_) {
    if (b.start != nullptr && b.start != MAP_FAILED) {
      ::munmap(b.start, b.length);
    }
  }
  buffers_.clear();

  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool V4L2Capture::grab_frame(cv::Mat& bgr_frame, int timeout_ms,
                             std::string& error_out) {
  if (!is_open()) {
    error_out = "V4L2 device is not open";
    return false;
  }

  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(fd_, &fds);

  timeval tv{};
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;

  const int r = ::select(fd_ + 1, &fds, nullptr, nullptr, &tv);
  if (r <= 0) {
    error_out = (r == 0) ? "V4L2 select timeout" : "V4L2 select error";
    return false;
  }

  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
    error_out = "VIDIOC_DQBUF failed: " + std::string(std::strerror(errno));
    return false;
  }

  if (buf.index >= buffers_.size()) {
    error_out = "V4L2 returned invalid buffer index";
    return false;  // do not requeue a buffer we cannot identify
  }
  const auto& mapped = buffers_[buf.index];
  if (buf.bytesused > mapped.length) {
    error_out = "V4L2 bytesused exceeds mapped buffer length";
    xioctl(fd_, VIDIOC_QBUF, &buf);
    return false;
  }

  bool ok = false;
  const auto* raw = static_cast<const uint8_t*>(mapped.start);
  if (config_.format == PixelFormat::MJPEG) {
    std::vector<uint8_t> jpeg_buf(raw, raw + buf.bytesused);
    bgr_frame = cv::imdecode(jpeg_buf, cv::IMREAD_COLOR);
    ok = !bgr_frame.empty();
  } else {
    ok = decode_yuyv_to_bgr(raw, buf.bytesused, config_.width, config_.height,
                            bgr_frame);
  }

  if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
    error_out = "VIDIOC_QBUF requeue failed";
    return false;
  }

  if (!ok) {
    error_out = "Failed to decode captured V4L2 frame";
  }
  return ok;
}

bool V4L2Capture::decode_yuyv_to_bgr(const uint8_t* data, size_t bytes,
                                     uint32_t width, uint32_t height,
                                     cv::Mat& bgr_out) {
  if (!data || width == 0 || height == 0) {
    return false;
  }
  const size_t expected = static_cast<size_t>(width) * height * 2;
  if (bytes < expected) {
    return false;
  }
  cv::Mat yuyv(static_cast<int>(height), static_cast<int>(width), CV_8UC2,
               const_cast<uint8_t*>(data));
  cv::cvtColor(yuyv, bgr_out, cv::COLOR_YUV2BGR_YUYV);
  return !bgr_out.empty();
}

cv::Mat V4L2Capture::generate_synthetic_frame(uint32_t width, uint32_t height,
                                              uint64_t frame_seq,
                                              const std::string& label) {
  cv::Mat frame(static_cast<int>(height), static_cast<int>(width), CV_8UC3,
                cv::Scalar(22, 28, 36));

  const int cx = static_cast<int>(width / 2);
  const int cy = static_cast<int>(height / 2);

  // Perspective patrol floor grid
  for (int i = -4; i <= 4; ++i) {
    cv::line(frame, cv::Point(cx + i * 25, cy),
             cv::Point(cx + i * 90, static_cast<int>(height)),
             cv::Scalar(48, 82, 68), 1);
  }
  for (int y = cy; y < static_cast<int>(height); y += 30) {
    cv::line(frame, cv::Point(0, y), cv::Point(static_cast<int>(width), y),
             cv::Scalar(48, 82, 68), 1);
  }

  // Moving patrol target marker
  const int target_x = cx + static_cast<int>(std::sin(frame_seq * 0.08) * (width * 0.25));
  cv::circle(frame, cv::Point(target_x, cy - 20), 18, cv::Scalar(60, 200, 120), 2);
  cv::drawMarker(frame, cv::Point(cx, cy), cv::Scalar(220, 220, 220),
                 cv::MARKER_CROSS, 18, 1);

  cv::putText(frame, label + " | seq=" + std::to_string(frame_seq),
              cv::Point(16, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6,
              cv::Scalar(220, 240, 255), 1);
  return frame;
}

}  // namespace patrol_vision
