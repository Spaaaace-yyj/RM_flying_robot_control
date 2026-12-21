#pragma once
#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <linux/videodev2.h>

namespace radxa_imx214 {
struct Frame {
  const uint8_t *y, *uv;
  unsigned y_stride, uv_stride;
  std::chrono::nanoseconds age;
  // Measured EOF-to-EOF frame period (smoothed). 0 until at least two frames.
  std::chrono::nanoseconds period{};
};

class Camera {
public:
  Camera() = default;
  Camera(const Camera &) = delete;
  Camera &operator=(const Camera &) = delete;
  ~Camera();
  void start(const std::string &device, const std::string &bus, unsigned width, unsigned height);
  void capture(const std::function<void(const Frame &)> &consume);
  void control(const std::string &name, int value);
  std::string path;
  unsigned width{}, height{};

private:
  struct Mapping { void *address; size_t size; };
  std::vector<std::vector<Mapping>> buffers_;
  int video_{-1}, bus_{-1};
  bool streaming_{false};
  v4l2_pix_format_mplane format_{};
  // Wall-clock (V4L2 buffer) timestamps of successive frames, used to measure
  // the frame period so the ROS node can report the exposure/frame-start time.
  int64_t last_ts_ns_{-1};
  std::chrono::nanoseconds period_{};
};
}  // namespace radxa_imx214
