// CMetaFile.cpp - decode a Nav2 .meta file with its meta code.
#include "nav2/CMetaFile.hpp"

#include <stdexcept>

#include "nav2/CBlowfish.hpp"

namespace nav2 {

namespace {

int HexDigit(char value)
{
    if (value >= '0' && value <= '9')
        return value - '0';
    if (value >= 'a' && value <= 'f')
        return value - 'a' + 10;
    if (value >= 'A' && value <= 'F')
        return value - 'A' + 10;
    throw std::invalid_argument("meta code contains a non-hexadecimal character");
}

} // namespace

CMetaFile::TCode CMetaFile::ParseCode(std::string_view hex)
{
    if (hex.size() != kCodeSize * 2)
        throw std::invalid_argument("meta code must have 32 hexadecimal characters");

    TCode code{};
    for (std::size_t i = 0; i < code.size(); ++i)
        code[i] = static_cast<unsigned char>((HexDigit(hex[2 * i]) << 4)
                                            | HexDigit(hex[2 * i + 1]));
    return code;
}

TBytes CMetaFile::Decode(TBytes const& encrypted, TCode const& code)
{
    TBytes out = encrypted;
    if (out.empty())
        return out;

    unsigned char key[kCodeSize];
    for (std::size_t i = 0; i < code.size(); ++i)
        key[i] = code[i];

    constexpr std::size_t kBlockSize = 0x400;
    CBlowfish cipher;
    for (std::size_t offset = 0; offset < out.size(); offset += kBlockSize) {
        std::size_t const chunk = std::min(kBlockSize, out.size() - offset);
        cipher.Initialize(*reinterpret_cast<unsigned char (*)[kCodeSize]>(key));
        cipher.Process(out.data() + offset, out.data() + offset,
                       static_cast<unsigned int>(chunk));
        cipher.Done();
    }
    return out;
}

} // namespace nav2
