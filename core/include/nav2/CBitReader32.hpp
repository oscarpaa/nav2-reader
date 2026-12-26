// CBitReader32.hpp - LSB-first bit reader over 32-bit little-endian words.
#pragma once

#include <cstddef>
#include <cstdint>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Mirrors TBitReader32 from NavCore 9.884: the stream is consumed from the
/// least significant bit of each 32-bit word upwards, and words are read
/// little-endian. Reading past the end yields zero bits.
class CBitReader32 {
public:
    CBitReader32() = default;
    CBitReader32(std::uint8_t const* data, std::size_t size,
                 std::size_t byteOffset = 0, std::size_t bitOffset = 0);
    explicit CBitReader32(TBytes const& data, std::size_t byteOffset = 0,
                          std::size_t bitOffset = 0);

    /// Read 1..32 bits, LSB first.
    std::uint32_t NextBits(unsigned count);

    std::uint8_t ReadU8() { return static_cast<std::uint8_t>(NextBits(8)); }
    std::uint16_t ReadU16() { return static_cast<std::uint16_t>(NextBits(16)); }
    std::uint32_t ReadU32() { return NextBits(32); }

    /// Advance to the next multiple of `boundary` bits.
    void Align(unsigned boundary = 8);
    void Skip(std::size_t count);

    std::size_t BitPosition() const { return position_; }
    std::size_t BytePosition() const { return position_ >> 3; }

private:
    std::uint32_t Word(std::size_t index) const;

    std::uint8_t const* data_ = nullptr;
    std::size_t size_ = 0;
    std::size_t position_ = 0;
};

} // namespace nav2
