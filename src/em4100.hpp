#pragma once

#include <stdint.h>

namespace em4100 {

constexpr uint8_t kFrameBits = 64;
constexpr uint8_t kFrameBytes = kFrameBits / 8;
constexpr uint8_t kHeaderBits = 9;
constexpr uint8_t kPayloadNibbles = 10;
constexpr uint8_t kNibbleBits = 4;
constexpr uint8_t kStopBits = 1;

static_assert(kHeaderBits + kPayloadNibbles * (kNibbleBits + 1) + kNibbleBits + kStopBits == kFrameBits);

struct Frame
{
  uint8_t bytes[kFrameBytes] = {};

  constexpr bool getBit(uint8_t index) const
  {
    const uint8_t mask = static_cast<uint8_t>(0x80U >> (index & 0x07U));
    return (bytes[index >> 3U] & mask) != 0;
  }

  constexpr void setBit(uint8_t index, bool value)
  {
    const uint8_t mask = static_cast<uint8_t>(0x80U >> (index & 0x07U));
    uint8_t &byte = bytes[index >> 3U];
    if (value) {
      byte |= mask;
    } else {
      byte &= static_cast<uint8_t>(~mask);
    }
  }
};

constexpr void appendBit(Frame &frame, uint8_t &index, bool bit)
{
  frame.setBit(index++, bit);
}

constexpr Frame buildFrame(uint8_t customerCode, uint32_t serialNumber)
{
  Frame frame{};
  const uint64_t payload = (static_cast<uint64_t>(customerCode) << 32U) | serialNumber;
  uint8_t bitIndex = 0;
  uint8_t columnParity[kNibbleBits] = {};

  for (uint8_t i = 0; i < kHeaderBits; ++i) {
    appendBit(frame, bitIndex, true);
  }

  for (uint8_t nibbleIndex = 0; nibbleIndex < kPayloadNibbles; ++nibbleIndex) {
    const uint8_t shift = static_cast<uint8_t>((kPayloadNibbles - 1U - nibbleIndex) * kNibbleBits);
    const uint8_t nibble = static_cast<uint8_t>((payload >> shift) & 0x0FU);
    uint8_t rowParity = 0;

    for (uint8_t column = 0; column < kNibbleBits; ++column) {
      const bool bit = ((nibble >> (kNibbleBits - 1U - column)) & 0x01U) != 0;
      appendBit(frame, bitIndex, bit);
      rowParity ^= bit;
      columnParity[column] ^= bit;
    }

    appendBit(frame, bitIndex, rowParity != 0);
  }

  for (uint8_t column = 0; column < kNibbleBits; ++column) {
    appendBit(frame, bitIndex, columnParity[column] != 0);
  }

  appendBit(frame, bitIndex, false);
  return frame;
}

constexpr Frame kKnownFrame = buildFrame(0x12U, 0x3456789AUL);
static_assert(kKnownFrame.bytes[0] == 0xFFU && kKnownFrame.bytes[1] == 0x8CU &&
              kKnownFrame.bytes[2] == 0xA6U && kKnownFrame.bytes[3] == 0x4AU &&
              kKnownFrame.bytes[4] == 0x98U && kKnownFrame.bytes[5] == 0xF8U &&
              kKnownFrame.bytes[6] == 0xCAU && kKnownFrame.bytes[7] == 0x96U,
              "EM4100 reference frame encoding changed");

} // namespace em4100
