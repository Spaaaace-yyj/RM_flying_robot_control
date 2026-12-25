#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>

#include "tofsense_m_driver/msg/tofsense_m_frame.hpp"
#include "tofsense_m_driver/protocol.hpp"

namespace tofsense_m_driver
{

namespace
{

bool baudToSpeed(int baud_rate, speed_t & speed)
{
  switch (baud_rate) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    case 1000000: speed = B1000000; return true;
    case 1500000: speed = B1500000; return true;
    case 2000000: speed = B2000000; return true;
    case 3000000: speed = B3000000; return true;
    default: return false;
  }
}

std::string toLower(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return value;
}

}  // namespace

class TofsenseMNode : public rclcpp::Node
{
public:
  using Clock = std::chrono::steady_clock;

  TofsenseMNode()
  : Node("tofsense_m")
  {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baud_rate_ = declare_parameter<int>("baud_rate", 921600);
    frame_id_ = declare_parameter<std::string>("frame_id", "tofsense_m_link");
    output_mode_ = toLower(declare_parameter<std::string>("output_mode", "active"));
    module_id_ = declare_parameter<int>("module_id", 0);
    query_rate_hz_ = declare_parameter<double>("query_rate_hz", 10.0);
    publish_depth_image_ = declare_parameter<bool>("publish_depth_image", true);
    publish_min_distance_ = declare_parameter<bool>("publish_min_distance", true);

    const auto frame_topic = declare_parameter<std::string>(
      "frame_topic", "tofsense_m/frame");
    const auto depth_image_topic = declare_parameter<std::string>(
      "depth_image_topic", "tofsense_m/depth_image");
    const auto min_distance_topic = declare_parameter<std::string>(
      "min_distance_topic", "tofsense_m/min_distance");

    if (output_mode_ != "active" && output_mode_ != "inquire") {
      throw std::runtime_error(
              "output_mode must be 'active' or 'inquire', got '" + output_mode_ + "'");
    }
    if (module_id_ < 0 || module_id_ > 255) {
      throw std::runtime_error("module_id must be in [0, 255]");
    }
    if (query_rate_hz_ <= 0.0) {
      throw std::runtime_error("query_rate_hz must be greater than zero");
    }
    speed_t speed{};
    if (!baudToSpeed(baud_rate_, speed)) {
      throw std::runtime_error(
              "unsupported baud_rate " + std::to_string(baud_rate_) +
              "; supported values: 9600, 19200, 38400, 57600, 115200, 230400, "
              "460800, 921600, 1000000, 1500000, 2000000, 3000000");
    }

    frame_pub_ = create_publisher<tofsense_m_driver::msg::TofsenseMFrame>(
      frame_topic, rclcpp::QoS(10));
    if (publish_depth_image_) {
      depth_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        depth_image_topic, rclcpp::QoS(10));
    }
    if (publish_min_distance_) {
      min_distance_pub_ = create_publisher<std_msgs::msg::Float32>(
        min_distance_topic, rclcpp::QoS(10));
    }

    parser_ = std::make_unique<Parser>(
      [this](const Frame & frame) {publishFrame(frame);});

    openSerial(speed);

    last_frame_time_ = Clock::now();
    next_query_time_ = last_frame_time_;

    RCLCPP_INFO(
      get_logger(),
      "TOFSense-M UART driver ready: port=%s baud=%d mode=%s frame_id=%s",
      serial_port_.c_str(), baud_rate_, output_mode_.c_str(), frame_id_.c_str());
    if (output_mode_ == "inquire") {
      RCLCPP_INFO(
        get_logger(), "UART query mode: module_id=%d, query_rate=%.1f Hz",
        module_id_, query_rate_hz_);
    }
  }

  ~TofsenseMNode() override
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  // Poll the serial port once. Returns false on a fatal serial error.
  bool pollOnce(int timeout_ms)
  {
    const auto now = Clock::now();

    if (output_mode_ == "inquire" && now >= next_query_time_) {
      const auto query = makeReadFrame(static_cast<uint8_t>(module_id_));
      if (!writeAll(query.data(), query.size())) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Failed to write TOFSense-M query frame to %s: %s",
          serial_port_.c_str(), std::strerror(errno));
      }
      const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / query_rate_hz_));
      next_query_time_ = now + period;
    }

    struct pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;

    const int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret < 0) {
      if (errno == EINTR) {
        return true;
      }
      RCLCPP_ERROR(
        get_logger(), "poll() failed on %s: %s",
        serial_port_.c_str(), std::strerror(errno));
      return false;
    }
    if (ret == 0) {
      checkDataWatchdog();
      return true;
    }

    if ((pfd.revents & POLLIN) != 0) {
      uint8_t buffer[1024];
      while (true) {
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
        if (n > 0) {
          parser_->append(buffer, static_cast<size_t>(n));
          continue;
        }
        if (n == 0) {
          // On a tty, read() can legally return 0 when no bytes are currently
          // available (especially with VMIN=0 or after a hangup). Do not treat
          // it as a fatal EOF: the next poll()/read() cycle will either get
          // data, EAGAIN, or report POLLHUP/POLLERR on a real disconnect.
          break;
        }
        if (errno == EINTR) {
          continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        RCLCPP_ERROR(
          get_logger(), "read() failed on %s: %s",
          serial_port_.c_str(), std::strerror(errno));
        return false;
      }
    }

    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      RCLCPP_ERROR(
        get_logger(), "Serial port %s disconnected (poll revents=0x%x)",
        serial_port_.c_str(), pfd.revents);
      return false;
    }

    checkDataWatchdog();
    return true;
  }

  size_t framesParsed() const
  {
    return parser_->framesParsed();
  }

private:
  void openSerial(speed_t speed)
  {
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error(
              "cannot open serial port " + serial_port_ + ": " + std::strerror(errno));
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) {
      throw std::runtime_error(
              "tcgetattr(" + serial_port_ + ") failed: " + std::strerror(errno));
    }

    cfmakeraw(&tty);
    tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE | PARENB | CSTOPB | CRTSCTS);
    tty.c_cflag |= static_cast<tcflag_t>(CS8 | CREAD | CLOCAL);
    tty.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    // With O_NONBLOCK, VMIN=1 makes a no-data read return EAGAIN instead of 0;
    // the poll() loop still drives all reads.
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;

    if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
      throw std::runtime_error(
              "failed to set baud rate " + std::to_string(baud_rate_) +
              " on " + serial_port_);
    }
    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      throw std::runtime_error(
              "tcsetattr(" + serial_port_ + ") failed: " + std::strerror(errno));
    }
    tcflush(fd_, TCIOFLUSH);
  }

  bool writeAll(const uint8_t * data, size_t size)
  {
    size_t offset = 0;
    while (offset < size) {
      const ssize_t n = ::write(fd_, data + offset, size - offset);
      if (n > 0) {
        offset += static_cast<size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfd;
        pfd.fd = fd_;
        pfd.events = POLLOUT;
        pfd.revents = 0;
        if (::poll(&pfd, 1, 50) > 0) {
          continue;
        }
      }
      return false;
    }
    return true;
  }

  void publishFrame(const Frame & frame)
  {
    last_frame_time_ = Clock::now();
    if (!first_frame_received_) {
      first_frame_received_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Received first TOFSense-M frame: id=%u pixels=%u system_time=%u ms",
        frame.id, frame.pixel_count, frame.system_time_ms);
    }

    const auto stamp = now();

    tofsense_m_driver::msg::TofsenseMFrame msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.id = frame.id;
    msg.system_time_ms = frame.system_time_ms;
    msg.pixel_count = frame.pixel_count;
    msg.pixels.reserve(frame.pixel_count);

    float min_distance = std::numeric_limits<float>::quiet_NaN();
    std::vector<float> image_values;
    if (publish_depth_image_) {
      image_values.assign(frame.pixel_count, std::numeric_limits<float>::quiet_NaN());
    }

    for (size_t i = 0; i < frame.pixels.size(); ++i) {
      const Pixel & pixel = frame.pixels[i];

      tofsense_m_driver::msg::TofsenseMPixel pixel_msg;
      pixel_msg.distance = pixel.distance_m;
      pixel_msg.status = pixel.status;
      pixel_msg.signal_strength = pixel.signal_strength;
      msg.pixels.push_back(pixel_msg);

      const bool valid = pixel.status == 0 && std::isfinite(pixel.distance_m) &&
        pixel.distance_m > 0.0F;
      if (valid) {
        if (std::isnan(min_distance) || pixel.distance_m < min_distance) {
          min_distance = pixel.distance_m;
        }
        if (publish_depth_image_) {
          image_values[i] = pixel.distance_m;
        }
      }
    }

    frame_pub_->publish(msg);

    if (publish_depth_image_) {
      const uint32_t side = frame.pixel_count == kPixelCount8x8 ? 8U : 4U;
      sensor_msgs::msg::Image image;
      image.header = msg.header;
      image.height = side;
      image.width = side;
      image.encoding = "32FC1";
      image.is_bigendian = 0;
      image.step = side * static_cast<uint32_t>(sizeof(float));
      image.data.resize(image.step * side);
      std::memcpy(image.data.data(), image_values.data(), image.data.size());
      depth_image_pub_->publish(image);
    }

    if (publish_min_distance_) {
      std_msgs::msg::Float32 min_msg;
      min_msg.data = min_distance;
      min_distance_pub_->publish(min_msg);
    }
  }

  void checkDataWatchdog()
  {
    const auto now = Clock::now();
    if (!first_frame_received_ &&
      now - last_frame_time_ > std::chrono::seconds(5))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "No TOFSense-M frame received on %s. Check wiring/power and that the "
        "module is configured for UART %s output.",
        serial_port_.c_str(), output_mode_.c_str());
    }
  }

  int fd_{-1};
  std::string serial_port_;
  int baud_rate_{921600};
  std::string frame_id_;
  std::string output_mode_;
  int module_id_{0};
  double query_rate_hz_{10.0};
  bool publish_depth_image_{true};
  bool publish_min_distance_{true};

  std::unique_ptr<Parser> parser_;
  rclcpp::Publisher<tofsense_m_driver::msg::TofsenseMFrame>::SharedPtr frame_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr min_distance_pub_;

  bool first_frame_received_{false};
  Clock::time_point last_frame_time_;
  Clock::time_point next_query_time_;
};

}  // namespace tofsense_m_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<tofsense_m_driver::TofsenseMNode>();
    // The serial read loop is driven here; spin_some keeps parameters and
    // shutdown services responsive without needing a second thread.
    while (rclcpp::ok()) {
      if (!node->pollOnce(5)) {
        rclcpp::shutdown();
        return EXIT_FAILURE;
      }
      if (!rclcpp::ok()) {
        break;
      }
      rclcpp::spin_some(node);
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("tofsense_m"), "%s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
