#ifndef TOFSENSE_M_DRIVER__PROTOCOL_HPP_
#define TOFSENSE_M_DRIVER__PROTOCOL_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace tofsense_m_driver
{

// NLink_TOFSense_M_Frame0 UART protocol constants.
constexpr uint8_t kFrameHeader = 0x57;
constexpr uint8_t kFunctionMarkOutput = 0x01;
constexpr uint8_t kFunctionMarkRead = 0x10;
constexpr uint8_t kPixelCount8x8 = 64;
constexpr uint8_t kPixelCount4x4 = 16;

// header(1) + function(1) + reserved(1) + id(1) + time(4) + pixel_count(1)
constexpr size_t kFixedPartSize = 9;
// six reserved bytes between the last pixel and the checksum
constexpr size_t kReservedTailSize = 6;
constexpr size_t kPixelSize = 6;

struct Pixel
{
  float distance_m{0.0F};
  uint8_t status{0};
  uint16_t signal_strength{0};
};

struct Frame
{
  uint8_t id{0};
  uint32_t system_time_ms{0};
  uint8_t pixel_count{0};
  std::vector<Pixel> pixels;
};

// UART frame size including header, payload, reserved tail and checksum.
// 8x8 -> 400 bytes, 4x4 -> 112 bytes.
size_t frameSize(uint8_t pixel_count);

// Sum of the first `size` bytes, truncated to 8 bits.
uint8_t checksum(const uint8_t * data, size_t size);

// Build the 8-byte UART query frame for one module ID:
// 57 10 FF FF <id> FF FF <checksum>.
std::vector<uint8_t> makeReadFrame(uint8_t id);

bool verifyFrame(const uint8_t * data, size_t size);

class Parser
{
public:
  using FrameCallback = std::function<void(const Frame &)>;

  explicit Parser(FrameCallback callback = {});

  // Feed raw serial bytes. Any number of complete or partial frames may be
  // present; junk bytes, truncated frames and false headers are dropped.
  void append(const uint8_t * data, size_t size);
  void reset();

  size_t framesParsed() const {return frames_parsed_;}
  size_t checksumErrors() const {return checksum_errors_;}
  size_t discardedBytes() const {return discarded_bytes_;}
  size_t bufferedBytes() const {return buffer_.size();}

private:
  void parseFrame(const uint8_t * data, uint8_t pixel_count);

  FrameCallback callback_;
  std::vector<uint8_t> buffer_;
  size_t frames_parsed_{0};
  size_t checksum_errors_{0};
  size_t discarded_bytes_{0};
};

}  // namespace tofsense_m_driver

#endif  // TOFSENSE_M_DRIVER__PROTOCOL_HPP_
