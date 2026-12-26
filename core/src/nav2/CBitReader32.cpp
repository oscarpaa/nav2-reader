// CBitReader32.cpp - LSB-first bit reader over 32-bit little-endian words.
#include "nav2/CBitReader32.hpp"

#include <stdexcept>

namespace nav2 {

namespace {

constexpr std::uint32_t MaskBits(unsigned count)
{
    return count >= 32 ? 0xFFFFFFFFu : ((1u << count) - 1u);
}

} // namespace

CBitReader32::CBitReader32(std::uint8_t const* data, std::size_t size,
                           std::size_t byteOffset, std::size_t bitOffset)
    : data_(data)
    , size_(size)
    , position_(byteOffset * 8 + bitOffset)
{
}

CBitReader32::CBitReader32(TBytes const& data, std::size_t byteOffset,
                           std::size_t bitOffset)
    : CBitReader32(data.data(), data.size(), byteOffset, bitOffset)
{
}

std::uint32_t CBitReader32::Word(std::size_t index) const
{
    std::size_t const offset = index * 4;
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4 && offset + i < size_; ++i)
        value |= static_cast<std::uint32_t>(data_[offset + i]) << (8 * i);
    return value;
}

std::uint32_t CBitReader32::NextBits(unsigned count)
{
    if (count == 0)
        return 0;
    if (count > 32)
        throw std::invalid_argument("CBitReader32::NextBits: count must be 1..32");

    std::size_t const index = position_ >> 5;
    unsigned const shift = static_cast<unsigned>(position_ & 31);

    std::uint32_t const first = Word(index) >> shift;
    std::uint32_t result;
    if (shift + count <= 32) {
        result = first & MaskBits(count);
    } else {
        std::uint32_t const second = Word(index + 1);
        result = (first | (second << (32 - shift))) & MaskBits(count);
    }
    position_ += count;
    return result;
}

void CBitReader32::Align(unsigned boundary)
{
    if (boundary == 0)
        return;
    position_ = (position_ + boundary - 1)
                & ~(static_cast<std::size_t>(boundary) - 1);
}

void CBitReader32::Skip(std::size_t count)
{
    position_ += count;
}

} // namespace nav2
