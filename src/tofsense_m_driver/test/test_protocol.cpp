#include <cmath>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "tofsense_m_driver/protocol.hpp"

using tofsense_m_driver::Frame;
using tofsense_m_driver::Parser;

namespace
{

int g_failures = 0;

void check(bool condition, const std::string & message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++g_failures;
  }
}

std::vector<uint8_t> parseHex(const std::string & hex)
{
  std::istringstream stream(hex);
  std::vector<uint8_t> bytes;
  std::string token;
  while (stream >> token) {
    bytes.push_back(static_cast<uint8_t>(std::stoul(token, nullptr, 16)));
  }
  return bytes;
}

// Complete sample from TOFSense-M User Manual V3.0 section 7.3.1 (400 bytes).
const char * kSample8x8Hex =
  "57 01 ff 00 03 a0 00 00 40 e0 81 07 00 9f 00 f0 "
  "43 03 00 58 00 c0 c8 03 00 55 00 90 e2 00 00 44 "
  "00 d0 84 00 00 57 00 18 79 00 00 61 00 e8 80 00 "
  "00 7a 00 90 65 00 00 8e 00 d8 d0 01 00 27 00 e8 "
  "74 02 00 28 00 00 f4 01 00 2e 00 f8 a7 00 00 39 "
  "00 50 c3 00 00 41 00 30 75 00 00 5b 00 70 94 00 "
  "00 61 00 00 7d 00 00 9b 00 30 e0 03 00 19 00 c8 "
  "79 09 00 1a 00 28 cf 0d 00 3a 00 b0 b3 00 00 20 "
  "00 30 75 00 00 31 00 60 6d 00 00 40 00 e8 80 00 "
  "00 4b 00 d0 84 00 00 71 00 40 3c 10 00 1e 00 88 "
  "b3 0f 00 24 00 20 b9 03 00 12 00 e8 26 0f 00 34 "
  "00 f0 d2 00 00 2c 00 c8 af 00 00 30 00 58 98 00 "
  "00 3a 00 f8 a7 00 00 47 00 d8 ed 11 09 1c 00 60 "
  "84 11 00 1c 00 e0 c8 10 00 21 00 d0 a1 10 00 25 "
  "00 88 90 00 00 1c 00 e0 ab 00 00 24 00 18 79 00 "
  "00 41 00 08 cf 00 00 41 00 68 47 14 ff 0b 00 c8 "
  "b4 14 00 0e 00 20 d6 13 00 11 00 d8 e1 13 00 14 "
  "00 d0 84 00 00 1d 00 f0 6c 11 00 19 00 a0 8c 00 "
  "00 47 00 90 65 00 00 50 00 88 41 22 ff 12 00 e8 "
  "f6 16 00 07 00 80 31 17 ff 0b 00 70 10 16 00 0c "
  "00 40 9c 00 00 20 00 f8 a7 00 00 32 00 80 bb 00 "
  "00 33 00 a0 8c 00 00 50 00 90 d6 02 ff 2c 00 b0 "
  "e1 22 ff 0b 00 40 19 01 ff 10 00 d8 d6 00 ff 11 "
  "00 28 a0 00 00 25 00 e8 80 00 00 2b 00 c8 af 00 "
  "00 25 00 90 65 00 00 3c 00 ff ff ff ff ff ff 7d ";

std::vector<uint8_t> make4x4Frame()
{
  std::vector<uint8_t> frame(tofsense_m_driver::frameSize(16), 0);
  frame[0] = tofsense_m_driver::kFrameHeader;
  frame[1] = tofsense_m_driver::kFunctionMarkOutput;
  frame[2] = 0xA5;
  frame[3] = 7;
  frame[4] = 0x40;
  frame[5] = 0xE2;
  frame[6] = 0x01;
  frame[7] = 0x00;
  frame[8] = 16;

  for (int i = 0; i < 16; ++i) {
    // Protocol payload is in micrometres (millimetres * 1000); tests sign extension.
    const int32_t micrometres = (i * 10 - 40) * 1000;
    const uint32_t raw = static_cast<uint32_t>(micrometres) & 0x00FFFFFFU;
    uint8_t * pixel = frame.data() + tofsense_m_driver::kFixedPartSize + i * 6;
    pixel[0] = static_cast<uint8_t>(raw & 0xFF);
    pixel[1] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    pixel[2] = static_cast<uint8_t>((raw >> 16) & 0xFF);
    pixel[3] = static_cast<uint8_t>(i % 3);
    pixel[4] = static_cast<uint8_t>(200 + i);
    pixel[5] = 0;
  }
  for (size_t i = 0; i < tofsense_m_driver::kReservedTailSize; ++i) {
    frame[frame.size() - 1 - tofsense_m_driver::kReservedTailSize + i] = 0xFF;
  }
  frame.back() = tofsense_m_driver::checksum(frame.data(), frame.size() - 1);
  return frame;
}

bool near(float a, float b)
{
  return std::fabs(a - b) < 1e-6F;
}

}  // namespace

int main()
{
  check(tofsense_m_driver::frameSize(64) == 400, "8x8 frame size is 400");
  check(tofsense_m_driver::frameSize(16) == 112, "4x4 frame size is 112");

  check(
    tofsense_m_driver::makeReadFrame(3) ==
    parseHex("57 10 ff ff 03 ff ff 66"),
    "query frame for id 3 matches the manual");

  // 1. Official 8x8 sample frame.
  {
    std::vector<Frame> frames;
    Parser parser([&frames](const Frame & frame) {frames.push_back(frame);});
    const auto sample = parseHex(kSample8x8Hex);
    check(sample.size() == 400, "sample frame is 400 bytes");

    parser.append(sample.data(), sample.size());

    check(frames.size() == 1, "sample frame parsed");
    check(parser.framesParsed() == 1, "parser frame counter");
    if (frames.size() == 1) {
      const Frame & frame = frames[0];
      check(frame.id == 0, "sample id");
      check(frame.system_time_ms == 40963, "sample system time");
      check(frame.pixel_count == 64, "sample pixel count");
      check(frame.pixels.size() == 64, "sample has 64 pixels");
      check(near(frame.pixels[0].distance_m, 0.492F), "pixel 0 distance");
      check(frame.pixels[0].status == 0, "pixel 0 status");
      check(frame.pixels[0].signal_strength == 159, "pixel 0 signal");
      check(near(frame.pixels[63].distance_m, 0.026F), "pixel 63 distance");
      check(frame.pixels[63].status == 0, "pixel 63 status");
      check(frame.pixels[63].signal_strength == 60, "pixel 63 signal");
    }
  }

  // 2. Byte-by-byte feed with garbage prefix and split headers.
  {
    std::vector<Frame> frames;
    Parser parser([&frames](const Frame & frame) {frames.push_back(frame);});
    const auto sample = parseHex(kSample8x8Hex);

    parser.append(nullptr, 0);
    const uint8_t garbage[] = {0x00, 0x11, 0x22, 0x33};
    parser.append(garbage, sizeof(garbage));
    for (uint8_t byte : sample) {
      parser.append(&byte, 1);
    }

    check(frames.size() == 1, "byte-by-byte parse with garbage prefix");
    check(parser.discardedBytes() == sizeof(garbage), "garbage bytes discarded");
  }

  // 3. Two frames back to back, plus a partial trailing frame.
  {
    std::vector<Frame> frames;
    Parser parser([&frames](const Frame & frame) {frames.push_back(frame);});
    const auto sample = parseHex(kSample8x8Hex);
    std::vector<uint8_t> data = sample;
    data.insert(data.end(), sample.begin(), sample.end());
    data.insert(data.end(), sample.begin(), sample.begin() + 100);

    parser.append(data.data(), data.size());

    check(frames.size() == 2, "two back-to-back frames parsed");
    check(parser.bufferedBytes() == 100, "partial trailing frame buffered");
  }

  // 4. Bad checksum is rejected, then the parser resynchronises.
  {
    std::vector<Frame> frames;
    Parser parser([&frames](const Frame & frame) {frames.push_back(frame);});
    auto bad = parseHex(kSample8x8Hex);
    bad.back() ^= 0xFFU;
    parser.append(bad.data(), bad.size());
    check(frames.empty(), "bad checksum frame rejected");
    check(parser.checksumErrors() == 1, "checksum error counted");

    const auto good = parseHex(kSample8x8Hex);
    parser.append(good.data(), good.size());
    check(frames.size() == 1, "parser recovers after bad checksum");
  }

  // 5. Synthetic 4x4 frame with negative int24 distances.
  {
    std::vector<Frame> frames;
    Parser parser([&frames](const Frame & frame) {frames.push_back(frame);});
    const auto frame = make4x4Frame();

    parser.append(frame.data(), frame.size());

    check(frames.size() == 1, "4x4 frame parsed");
    if (frames.size() == 1) {
      check(frames[0].id == 7, "4x4 id");
      check(frames[0].system_time_ms == 123456, "4x4 system time");
      check(frames[0].pixel_count == 16, "4x4 pixel count");
      check(frames[0].pixels.size() == 16, "4x4 has 16 pixels");
      check(near(frames[0].pixels[0].distance_m, -0.040F), "negative int24 distance");
      check(near(frames[0].pixels[4].distance_m, 0.0F), "zero distance");
      check(near(frames[0].pixels[15].distance_m, 0.110F), "positive distance");
      check(frames[0].pixels[15].status == 0, "4x4 status");
      check(frames[0].pixels[15].signal_strength == 215, "4x4 signal");
    }
  }

  if (g_failures == 0) {
    std::cout << "All TOFSense-M protocol tests passed\n";
    return 0;
  }
  std::cerr << g_failures << " test(s) failed\n";
  return 1;
}
