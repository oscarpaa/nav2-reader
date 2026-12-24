// COsalText.hpp - TomTom OSAL text encoding helpers.
#pragma once

#include <cstddef>
#include <cstdint>

namespace nav2 {

/// Ported from libosal.so (NavCore 9.884).
///
/// Plain ASCII characters are represented as 16-bit units 0x2100 + c (high
/// byte 0x21, low byte c). Larger code points use a base-213 pair encoding.
class COsalText {
public:
    /// _Z13EncodeUnicodei: code point -> 16-bit "unicode" unit.
    static std::uint32_t EncodeUnicode(std::uint32_t code);

    /// _Z13DecodeUnicodehh: a stored byte pair (low byte, high byte) -> code point.
    static std::uint32_t DecodeUnicode(std::uint8_t first, std::uint8_t second);

    /// _Z13DoConvertTo16Phii: expand `length` bytes of `buffer` into 16-bit
    /// units (each byte b becomes b | 0x21 << 8), written back to front, and
    /// prefix the result with ">>". `maxLength` is the buffer capacity in
    /// bytes. Returns the new length in bytes. If the buffer already starts
    /// with ">>" it is left alone and (length + 1) * 2 is returned.
    static std::size_t DoConvertTo16(std::uint8_t* buffer, int length, int maxLength);
};

} // namespace nav2
