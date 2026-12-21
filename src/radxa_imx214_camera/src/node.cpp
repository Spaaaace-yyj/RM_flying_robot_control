#include "camera.hpp"
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>
#include <opencv2/imgproc.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace radxa_imx214 {
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Trigger = std_srvs::srv::Trigger;
using Descriptor = rcl_interfaces::msg::ParameterDescriptor;
using Result = rcl_interfaces::msg::SetParametersResult;

class CameraNode : public rclcpp::Node {
public:
  explicit CameraNode(const rclcpp::NodeOptions &options) : Node("imx214", options) {
    Descriptor fixed;
    fixed.read_only = true;
    auto device = declare_parameter("device", std::string("auto"), fixed);
    auto bus = declare_parameter("i2c_device", std::string("/dev/i2c-3"), fixed);
    frame_id_ = declare_parameter("frame_id", std::string("imx214_optical_frame"), fixed);
    encoding_ = declare_parameter("encoding", std::string("mono8"), fixed);
    if (encoding_ != "mono8" && encoding_ != "bgr8" && encoding_ != "nv12")
      throw std::invalid_argument("encoding must be mono8, nv12 or bgr8");
    int w = declare_parameter("width", 640, fixed);
    int h = declare_parameter("height", 480, fixed);
    if (!((w == 640 && h == 480) || (w == 1280 && h == 720) || (w == 1920 && h == 1080)))
      throw std::invalid_argument("Supported sizes: 640x480, 1280x720, 1920x1080");
    int fps = declare_parameter("publish_fps", 15, fixed);
    if (fps < 0 || fps > 120) throw std::invalid_argument("publish_fps must be 0..120");
    if (fps) period_ = std::chrono::nanoseconds(1000000000 / fps);
    // The VIN BSP timestamps buffers at end-of-frame (V4L2_BUF_FLAG_TSTAMP_SRC_EOF),
    // which is ~one frame after the exposure/frame start. "start_of_frame" removes
    // that one measured frame period so header.stamp refers to the frame start
    // (exposure instant) instead of frame completion. "end_of_frame" keeps the
    // legacy behaviour.
    timestamp_mode_ = declare_parameter("timestamp_mode", std::string("start_of_frame"));
    if (timestamp_mode_ != "end_of_frame" && timestamp_mode_ != "start_of_frame")
      throw std::invalid_argument("timestamp_mode must be end_of_frame or start_of_frame");
    timestamp_offset_sec_ = declare_parameter("timestamp_offset_sec", 0.0);
    auto url = declare_parameter("camera_info_url", std::string(""), fixed);
    info_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, "imx214");
    if (!url.empty() && !info_->loadCameraInfo(url)) throw std::invalid_argument("Invalid camera_info_url");
    auto declare_control = [&](const char *name, int value, int min, int max, const char *unit) {
      Descriptor d;
      d.description = unit;
      rcl_interfaces::msg::IntegerRange range;
      range.from_value = min;
      range.to_value = max;
      range.step = 1;
      d.integer_range.push_back(range);
      return declare_parameter(name, value, d);
    };
    auto exposure = declare_control("exposure", 800, 1, 2000, "Integration time in sensor lines");
    auto gain = declare_control("gain", 16, 16, 256, "Analog gain, 16 = 1x");
    auto focus = declare_control("focus", 336, 0, 1023, "AD5820 focus DAC code");
    camera_.start(device, bus, w, h);
    camera_.control("exposure", exposure);
    camera_.control("gain", gain);
    camera_.control("focus", focus);
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    images_ = create_publisher<Image>("~/image_raw", qos);
    infos_ = create_publisher<Info>("~/camera_info", qos);
    changes_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &params) {
      Result out;
      std::vector<rclcpp::Parameter> undo;
      try {
        for (const auto &p : params) {
          auto name = p.get_name();
          if (name != "focus" && name != "gain" && name != "exposure") continue;
          auto v = p.as_int();
          const int lo = name == "gain" ? 16 : name == "focus" ? 0 : 1;
          const int hi = name == "gain" ? 256 : name == "focus" ? 1023 : 2000;
          if (v < lo || v > hi) throw std::invalid_argument("Out of range: " + name);
        }
        for (const auto &p : params) {
          auto name = p.get_name();
          if (name != "focus" && name != "gain" && name != "exposure") continue;
          undo.push_back(get_parameter(name));
          camera_.control(name, p.as_int());
        }
        out.successful = true;
      } catch (const std::exception &e) {
        out.reason = e.what();
        for (auto i = undo.rbegin(); i != undo.rend(); ++i) {
          try { camera_.control(i->get_name(), i->as_int()); }
          catch (const std::exception &err) { RCLCPP_ERROR(get_logger(), "Rollback: %s", err.what()); }
        }
      }
      return out;
    });
    autofocus_ = create_service<Trigger>("~/autofocus",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) { scan(*response); });
    RCLCPP_INFO(get_logger(), "%s: %ux%u NV12M -> %s", camera_.path.c_str(),
                camera_.width, camera_.height, encoding_.c_str());
    worker_ = std::thread([this] {
      while (running_ && rclcpp::ok()) {
        try { camera_.capture([this](const Frame &f) { on_frame(f); }); }
        catch (const std::exception &err) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "%s", err.what());
          std::this_thread::sleep_for(50ms);
        }
      }
    });
  }
  ~CameraNode() override {
    running_ = false;
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

private:
  double measure(int position) {
    camera_.control("focus", position);
    std::unique_lock<std::mutex> lock(mutex_);
    earliest_ = std::chrono::steady_clock::now() + 100ms;
    remaining_ = 5;  // Drain queued buffers and allow the lens to settle.
    if (!cv_.wait_for(lock, 3s, [this] { return !running_ || remaining_ == 0; }) || !running_) {
      remaining_ = 0;
      throw std::runtime_error("No fresh frame for autofocus");
    }
    return score_;
  }
  void scan(Trigger::Response &out) {
    int original = get_parameter("focus").as_int(), best = original;
    double highest = -1;
    auto sample = [&](int p) {
      auto score = measure(p);
      if (score > highest) { highest = score; best = p; }
    };
    try {
      for (int p = 0; p < 1024; p += 64) sample(p);
      sample(1023);
      const int lo = std::max(0, best - 64), hi = std::min(1023, best + 64);
      for (int p = lo; p <= hi; p += 16) sample(p);
      if (highest <= 0) throw std::runtime_error("Insufficient image texture");
      auto result = set_parameter(rclcpp::Parameter("focus", best));
      if (!result.successful) throw std::runtime_error(result.reason);
      out.success = true;
      out.message = "focus=" + std::to_string(best);
    } catch (const std::exception &e) {
      out.message = e.what();
      try { camera_.control("focus", original); }
      catch (const std::exception &err) { out.message += std::string("; restore: ") + err.what(); }
    }
  }
  void on_frame(const Frame &f) {
    auto t = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (remaining_ && t >= earliest_ && --remaining_ == 0) {
        double sum = 0;
        const auto s = f.y_stride;
        for (unsigned y = 1; y + 1 < camera_.height; y += 4) {
          auto row = f.y + y*s;
          for (unsigned x = 1; x + 1 < camera_.width; x += 4) {
            auto p = row + x;
            int lap = 4*p[0] - p[-1] - p[1] - *(p-s) - *(p+s);
            sum += lap*lap;
          }
        }
        score_ = sum;
        cv_.notify_one();
      }
    }
    if (period_.count()) {
      if (t < next_) return;
      next_ = std::max(next_ + period_, t + period_ / 2);
    }
    bool image = images_->get_subscription_count() || images_->get_intra_process_subscription_count();
    bool info = infos_->get_subscription_count() || infos_->get_intra_process_subscription_count();
    if (!image && !info) return;
    std_msgs::msg::Header header;
    auto stamp = now();
    if (!get_clock()->ros_time_is_active()) {
      stamp = stamp - rclcpp::Duration(f.age);
      // Move the stamp from end-of-frame back to the frame start / exposure time.
      if (timestamp_mode_ == "start_of_frame" && f.period.count() > 0)
        stamp = stamp - rclcpp::Duration(f.period);
      if (timestamp_offset_sec_ != 0.0)
        stamp = stamp + rclcpp::Duration::from_seconds(timestamp_offset_sec_);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "timestamp_mode=%s frame_period=%.3f ms timestamp_offset=%.3f ms",
          timestamp_mode_.c_str(), f.period.count() / 1e6, timestamp_offset_sec_ * 1e3);
    }
    header.stamp = stamp;
    header.frame_id = frame_id_;
    const auto w = camera_.width, h = camera_.height;
    if (image) {
      // Inter-process publish serializes before returning. Intra-process readers
      // take ownership, so give them a separate message.
      std::unique_ptr<Image> owned;
      if (images_->get_intra_process_subscription_count()) owned = std::make_unique<Image>();
      Image &msg = owned ? *owned : reusable_;
      msg.header = header;
      msg.width = w;
      msg.height = h;
      msg.encoding = encoding_;
      msg.step = w * (encoding_ == "bgr8" ? 3 : 1);
      const size_t y_size = size_t(w) * h;
      msg.data.resize(size_t(msg.step) * h + (encoding_ == "nv12" ? y_size / 2 : 0));
      if (encoding_ == "bgr8") {
        cv::Mat y(h, w, CV_8UC1, const_cast<uint8_t *>(f.y), f.y_stride);
        cv::Mat uv(h/2, w/2, CV_8UC2, const_cast<uint8_t *>(f.uv), f.uv_stride);
        cv::Mat dest(h, w, CV_8UC3, msg.data.data(), msg.step);
        cv::cvtColorTwoPlane(y, uv, dest, cv::COLOR_YUV2BGR_NV12);
      } else {
        auto copy = [w](uint8_t *dst, const uint8_t *src, unsigned stride, unsigned rows) {
          if (stride == w) std::memcpy(dst, src, size_t(w)*rows);
          else for (unsigned row = 0; row < rows; ++row)
            std::memcpy(dst + row*w, src + row*stride, w);
        };
        copy(msg.data.data(), f.y, f.y_stride, h);
        if (encoding_ == "nv12") copy(msg.data.data() + y_size, f.uv, f.uv_stride, h/2);
      }
      if (owned) images_->publish(std::move(owned));
      else images_->publish(msg);
    }
    if (info) {
      auto msg = info_->getCameraInfo();
      if (msg.width != w || msg.height != h) msg = Info{};
      msg.width = w;
      msg.height = h;
      msg.header = header;
      infos_->publish(msg);
    }
  }

  Camera camera_;
  Image reusable_;
  std::string frame_id_, encoding_;
  rclcpp::Publisher<Image>::SharedPtr images_;
  rclcpp::Publisher<Info>::SharedPtr infos_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> info_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr changes_;
  rclcpp::Service<Trigger>::SharedPtr autofocus_;
  std::chrono::nanoseconds period_{};
  std::string timestamp_mode_;
  double timestamp_offset_sec_{0.0};
  std::chrono::steady_clock::time_point next_{}, earliest_{};
  std::mutex mutex_;
  std::condition_variable cv_;
  int remaining_{};
  double score_{};
  std::atomic<bool> running_{true};
  std::thread worker_;
};
}  // namespace radxa_imx214

RCLCPP_COMPONENTS_REGISTER_NODE(radxa_imx214::CameraNode)
