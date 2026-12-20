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
};
}  // namespace radxa_imx214
