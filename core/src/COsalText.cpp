// COsalText.cpp - TomTom OSAL text encoding helpers.
#include "nav2/COsalText.hpp"

namespace nav2 {

std::uint32_t COsalText::EncodeUnicode(std::uint32_t code)
{
    if (code <= 255)
        return code + 8448;
    std::uint32_t x = code;
    if (x >= 61440)
        x -= 20480;
    std::uint32_t const quotient = x / 213;
    std::uint32_t const remainder = x % 213;

    std::uint32_t low = remainder + 35;
    if (low > 90)
        low = remainder + 37;
    else if (low > 36)
        low = remainder + 36;

    std::uint32_t high = quotient + 35;
    if (high > 90)
        return ((high + 2) << 8) + low;
    if (high == 36)
        return 9216 + low;
    return ((high + 1) << 8) + low;
}

std::uint32_t COsalText::DecodeUnicode(std::uint8_t first, std::uint8_t second)
{
    if (first == 0 || second <= 33) {
        switch (first) {
        case 0x80:
            return 0x20AC;
        case 0xA7:
            return 0x131;
        case 0xBD:
            return 0x141;
        case 0xBE:
            return 0x142;
        default:
            return first;
        }
    }
    std::uint32_t a = first;
    std::uint32_t b = second;
    if (a > 92)
        a -= 2;
    else if (a > 37)
        a -= 1;
    if (b > 92)
        b -= 2;
    else if (b > 37)
        b -= 1;
    std::uint32_t value = 213 * b + (a - 7490);
    if (value >= 40960)
        value += 20480;
    return value;
}

std::size_t COsalText::DoConvertTo16(std::uint8_t* buffer, int length, int maxLength)
{
    if (length > 1 && buffer[0] == '>' && buffer[1] == '>')
        return static_cast<std::size_t>(length + 1) * 2;

    int count = (maxLength - 2) / 2;
    if (count > length)
        count = length;
    if (count < 0)
        count = 0;
    for (int i = count - 1; i >= 0; --i) {
        buffer[(i + 1) * 2] = buffer[i];
        buffer[(i + 1) * 2 + 1] = '!';
    }
    buffer[0] = '>';
    buffer[1] = '>';
    return static_cast<std::size_t>(count + 1) * 2;
}

} // namespace nav2
