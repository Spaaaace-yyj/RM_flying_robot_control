#include "tofsense_m_driver/protocol.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

namespace tofsense_m_driver
{

size_t frameSize(uint8_t pixel_count)
{
  return kFixedPartSize + kPixelSize * static_cast<size_t>(pixel_count) +
         kReservedTailSize + 1;
}

uint8_t checksum(const uint8_t * data, size_t size)
{
  uint8_t sum = 0;
  for (size_t i = 0; i < size; ++i) {
    sum = static_cast<uint8_t>(sum + data[i]);
  }
  return sum;
}

std::vector<uint8_t> makeReadFrame(uint8_t id)
{
  std::vector<uint8_t> frame = {
    kFrameHeader, kFunctionMarkRead, 0xFF, 0xFF, id, 0xFF, 0xFF, 0x00};
  frame[7] = checksum(frame.data(), 7);
  return frame;
}

bool verifyFrame(const uint8_t * data, size_t size)
{
  if (size < kFixedPartSize + kReservedTailSize + 1) {
    return false;
  }
  if (data[0] != kFrameHeader || data[1] != kFunctionMarkOutput) {
    return false;
  }
  const uint8_t pixel_count = data[8];
  if (pixel_count != kPixelCount8x8 && pixel_count != kPixelCount4x4) {
    return false;
  }
  if (size != frameSize(pixel_count)) {
    return false;
  }
  return checksum(data, size - 1) == data[size - 1];
}

Parser::Parser(FrameCallback callback)
: callback_(std::move(callback))
{
}

void Parser::reset()
{
  buffer_.clear();
}

void Parser::append(const uint8_t * data, size_t size)
{
  if (data == nullptr || size == 0) {
    return;
  }
  buffer_.insert(buffer_.end(), data, data + size);

  while (true) {
    if (buffer_.size() < 2) {
      return;
    }

    // Locate the two-byte frame prefix 0x57 0x01.
    size_t header_index = 0;
    while (header_index + 1 < buffer_.size() &&
      !(buffer_[header_index] == kFrameHeader &&
      buffer_[header_index + 1] == kFunctionMarkOutput))
    {
      ++header_index;
    }

    if (header_index + 1 >= buffer_.size()) {
      // No complete header. Keep a trailing 0x57 because it may be the first
      // byte of a header split across two serial reads.
      if (buffer_.back() == kFrameHeader) {
        discarded_bytes_ += buffer_.size() - 1;
        buffer_.erase(buffer_.begin(), buffer_.end() - 1);
      } else {
        discarded_bytes_ += buffer_.size();
        buffer_.clear();
      }
      return;
    }

    if (header_index > 0) {
      discarded_bytes_ += header_index;
      buffer_.erase(buffer_.begin(), buffer_.begin() + header_index);
    }

    if (buffer_.size() < kFixedPartSize) {
      return;
    }

    const uint8_t pixel_count = buffer_[8];
    if (pixel_count != kPixelCount8x8 && pixel_count != kPixelCount4x4) {
      // False header inside noise or payload: drop one byte and keep scanning.
      ++discarded_bytes_;
      buffer_.erase(buffer_.begin());
      continue;
    }

    const size_t total_size = frameSize(pixel_count);
    if (buffer_.size() < total_size) {
      return;
    }

    if (!verifyFrame(buffer_.data(), total_size)) {
      ++checksum_errors_;
      ++discarded_bytes_;
      buffer_.erase(buffer_.begin());
      continue;
    }

    parseFrame(buffer_.data(), pixel_count);
    buffer_.erase(buffer_.begin(), buffer_.begin() + total_size);
  }
}

void Parser::parseFrame(const uint8_t * data, uint8_t pixel_count)
{
  Frame frame;
  frame.id = data[3];
  frame.system_time_ms =
    static_cast<uint32_t>(data[4]) |
    (static_cast<uint32_t>(data[5]) << 8) |
    (static_cast<uint32_t>(data[6]) << 16) |
    (static_cast<uint32_t>(data[7]) << 24);
  frame.pixel_count = pixel_count;
  frame.pixels.reserve(pixel_count);

  const uint8_t * pixel = data + kFixedPartSize;
  for (uint8_t i = 0; i < pixel_count; ++i, pixel += kPixelSize) {
    const uint32_t raw =
      static_cast<uint32_t>(pixel[0]) |
      (static_cast<uint32_t>(pixel[1]) << 8) |
      (static_cast<uint32_t>(pixel[2]) << 16);
    // Sign-extend the 24-bit two's-complement value. The raw unit is
    // 0.001 mm (micrometres): manual example 0x0781e0 = 492000 -> 492 mm.
    const int32_t raw_signed = (raw & 0x800000U) != 0U ?
      static_cast<int32_t>(raw | 0xFF000000U) : static_cast<int32_t>(raw);

    Pixel parsed;
    parsed.distance_m = static_cast<float>(raw_signed) / 1000000.0F;
    parsed.status = pixel[3];
    parsed.signal_strength =
      static_cast<uint16_t>(pixel[4]) |
      (static_cast<uint16_t>(pixel[5]) << 8);
    frame.pixels.push_back(parsed);
  }

  ++frames_parsed_;
  if (callback_) {
    callback_(frame);
  }
}

}  // namespace tofsense_m_driver
