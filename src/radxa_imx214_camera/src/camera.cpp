#include "camera.hpp"
#include <algorithm>
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace radxa_imx214 {
namespace {
constexpr auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
int checked(int result, const std::string &what) {
  if (result < 0) throw std::system_error(errno, std::generic_category(), what);
  return result;
}
int call(int fd, unsigned long request, void *data) {
  int rc;
  do { rc = ioctl(fd, request, data); } while (rc < 0 && errno == EINTR);
  return rc;
}
std::string vin_device() {
  for (const auto &entry : std::filesystem::directory_iterator("/sys/class/video4linux")) {
    std::string name;
    if (std::getline(std::ifstream(entry.path() / "name"), name) && name == "vin_video0")
      return "/dev/" + entry.path().filename().string();
  }
  throw std::runtime_error("vin_video0 missing: check A7Z overlay and vin_v4l2");
}
struct Buffer {
  v4l2_plane planes[VIDEO_MAX_PLANES]{};
  v4l2_buffer b{};
  Buffer() {
    b.type = type;
    b.memory = V4L2_MEMORY_MMAP;
    b.length = VIDEO_MAX_PLANES;
    b.m.planes = planes;
  }
};
}  // namespace

Camera::~Camera() {
  auto t = type;
  if (streaming_) call(video_, VIDIOC_STREAMOFF, &t);
  for (auto &buffer : buffers_)
    for (auto &plane : buffer) munmap(plane.address, plane.size);
  if (bus_ >= 0) close(bus_);
  if (video_ >= 0) close(video_);
}

void Camera::start(const std::string &device, const std::string &bus, unsigned w, unsigned h) {
  path = device == "auto" ? vin_device() : device;
  video_ = checked(open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC), path);
  bus_ = checked(open(bus.c_str(), O_RDWR | O_CLOEXEC), bus);
  int input = 0;
  checked(call(video_, VIDIOC_S_INPUT, &input), "VIDIOC_S_INPUT");
  v4l2_format f{};
  f.type = type;
  f.fmt.pix_mp.width = w;
  f.fmt.pix_mp.height = h;
  f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12M;
  checked(call(video_, VIDIOC_S_FMT, &f), "VIDIOC_S_FMT");
  v4l2_requestbuffers req{};
  req.type = type;
  req.memory = V4L2_MEMORY_MMAP;
  req.count = 4;
  checked(call(video_, VIDIOC_REQBUFS, &req), "VIDIOC_REQBUFS");
  if (req.count < 2) throw std::runtime_error("Insufficient VIN buffers");
  buffers_.resize(req.count);
  for (unsigned i = 0; i < req.count; ++i) {
    Buffer buffer;
    buffer.b.index = i;
    checked(call(video_, VIDIOC_QUERYBUF, &buffer.b), "VIDIOC_QUERYBUF");
    if (buffer.b.length < 1 || buffer.b.length > 2) throw std::runtime_error("VIN plane count changed");
    for (unsigned j = 0; j < buffer.b.length; ++j) {
      auto &p = buffer.planes[j];
      auto addr = mmap(nullptr, p.length, PROT_READ | PROT_WRITE, MAP_SHARED, video_, p.m.mem_offset);
      if (addr == MAP_FAILED) checked(-1, "VIN mmap");
      buffers_[i].push_back({addr, p.length});
    }
    checked(call(video_, VIDIOC_QBUF, &buffer.b), "VIDIOC_QBUF");
  }
  auto t = type;
  checked(call(video_, VIDIOC_STREAMON, &t), "VIDIOC_STREAMON");
  streaming_ = true;
  // This VIN BSP can return the preceding mode until STREAMON.
  checked(call(video_, VIDIOC_G_FMT, &f), "VIDIOC_G_FMT");
  format_ = f.fmt.pix_mp;
  width = format_.width;
  height = format_.height;
  if (width != w || height != h || format_.pixelformat != V4L2_PIX_FMT_NV12M ||
      format_.num_planes < 1 || format_.num_planes > 2)
    throw std::runtime_error("VIN negotiated an unexpected resolution or NV12M layout");
  if (buffers_.front().size() != format_.num_planes) throw std::runtime_error("VIN buffer layout mismatch");
}

void Camera::capture(const std::function<void(const Frame &)> &consume) {
  pollfd pfd{video_, POLLIN, 0};
  int ready = poll(&pfd, 1, 1000);
  if (ready < 0 && errno == EINTR) return;
  checked(ready, "VIN poll");
  if (!ready) throw std::runtime_error("VIN frame timeout");
  Buffer buffer;
  int rc = call(video_, VIDIOC_DQBUF, &buffer.b);
  if (rc < 0 && errno == EAGAIN) return;
  checked(rc, "VIDIOC_DQBUF");
  auto &b = buffer.b;
  // Requeue even when the consumer rejects a bad frame.
  try {
    const auto &maps = buffers_.at(b.index);
    auto plane = [&](unsigned j, size_t required) {
      const auto &mapping = maps.at(j);
      const auto &p = buffer.planes[j];
      if (j >= b.length || p.bytesused > mapping.size || p.data_offset > p.bytesused ||
          required > p.bytesused - p.data_offset)
        throw std::runtime_error("Truncated NV12M plane");
      return static_cast<const uint8_t *>(mapping.address) + p.data_offset;
    };
    if (!(b.flags & V4L2_BUF_FLAG_ERROR)) {
      const bool packed = format_.num_planes == 1;
      auto stride = [&](unsigned j) {
        auto n = format_.plane_fmt[j].bytesperline;
        // A7Z VIN reports interleaved UV pairs per line rather than UV bytes.
        if (j == 1 && n != 0 && 2ULL * n == format_.plane_fmt[0].bytesperline && n < width)
          return 2U*n;
        if (n && n < width) throw std::runtime_error("Invalid VIN stride");
        return n ? n : width;
      };
      const auto ys = stride(0), uvs = stride(packed ? 0 : 1);
      const size_t ysize = size_t(ys) * height, uvsize = size_t(uvs) * height / 2;
      auto y = plane(0, packed ? ysize + uvsize : ysize);
      auto uv = packed ? y + ysize : plane(1, uvsize);
      using namespace std::chrono;
      nanoseconds age{};
      if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        auto delta = seconds(now.tv_sec - b.timestamp.tv_sec) + nanoseconds(now.tv_nsec) -
                     microseconds(b.timestamp.tv_usec);
        if (delta >= nanoseconds::zero() && delta < seconds(2)) age = delta;
      }
      // Measure the EOF-to-EOF frame period. The VIN BSP stamps every buffer at
      // end-of-frame (V4L2_BUF_FLAG_TSTAMP_SRC_EOF), so this period is the best
      // available estimate of the sensor readout duration.
      const int64_t ts_ns = static_cast<int64_t>(b.timestamp.tv_sec) * 1000000000LL +
                            static_cast<int64_t>(b.timestamp.tv_usec) * 1000LL;
      if (last_ts_ns_ >= 0) {
        const int64_t d = ts_ns - last_ts_ns_;
        if (d > 1000000 && d < 1000000000) {  // 1 ms .. 1 s, ignore glitches
          if (period_.count() == 0) period_ = nanoseconds(d);
          else period_ = nanoseconds(static_cast<int64_t>(period_.count() * 0.9 + d * 0.1));
        }
      }
      last_ts_ns_ = ts_ns;
      consume({y, uv, ys, uvs, age, period_});
    }
  } catch (...) {
    checked(call(video_, VIDIOC_QBUF, &b), "VIDIOC_QBUF");
    throw;
  }
  checked(call(video_, VIDIOC_QBUF, &b), "VIDIOC_QBUF");
}

void Camera::control(const std::string &name, int value) {
  const bool focus = name == "focus";
  unsigned long addr = focus ? 0x0c : 0x10;
  checked(ioctl(bus_, I2C_SLAVE_FORCE, addr), "I2C_SLAVE_FORCE " + name);
  auto write = [&](uint8_t *bytes, uint16_t len) {
    i2c_msg msg{static_cast<uint16_t>(addr), 0, len, bytes};
    i2c_rdwr_ioctl_data tx{&msg, 1};
    if (checked(call(bus_, I2C_RDWR, &tx), "I2C_RDWR " + name) != 1)
      throw std::runtime_error("Incomplete I2C transfer: " + name);
  };
  if (focus) {
    unsigned v = (value << 4) | 1;
    uint8_t data[]{uint8_t(v >> 8), uint8_t(v)};
    write(data, sizeof(data));
  } else {
    bool gain = name == "gain";
    int reg = gain ? 0x04 : 0x02;
    int v = gain ? 512 - 8192 / value : value;
    uint8_t hi[]{0x02, uint8_t(reg), uint8_t(v >> 8)};
    uint8_t lo[]{0x02, uint8_t(reg + 1), uint8_t(v)};
    write(hi, sizeof(hi));
    write(lo, sizeof(lo));
  }
}
}  // namespace radxa_imx214
