// CBlowFishCBC.cpp - C++ implementation of the CBlowFishCBC class.
#include "nav2/CBlowFishCBC.hpp"

namespace nav2 {

namespace {

constexpr unsigned int kBlockSize = 8;

std::uint32_t load_le(unsigned char const* p)
{
    return static_cast<std::uint32_t>(p[0])
           | (static_cast<std::uint32_t>(p[1]) << 8)
           | (static_cast<std::uint32_t>(p[2]) << 16)
           | (static_cast<std::uint32_t>(p[3]) << 24);
}

void store_le(unsigned char* p, std::uint32_t value)
{
    p[0] = static_cast<unsigned char>(value);
    p[1] = static_cast<unsigned char>(value >> 8);
    p[2] = static_cast<unsigned char>(value >> 16);
    p[3] = static_cast<unsigned char>(value >> 24);
}

} // namespace

void CBlowFishCBC::Initialize(unsigned char const* key, unsigned int keyLength, bool cbc)
{
    core_.Initialize(key, keyLength);
    cbc_ = cbc;
}

void CBlowFishCBC::Blowfish_encipher(std::uint32_t& left, std::uint32_t& right,
                                    std::uint32_t chainLeft, std::uint32_t chainRight)
{
    left ^= chainLeft;
    right ^= chainRight;
    core_.Blowfish_encipher(left, right);
}

void CBlowFishCBC::Blowfish_decipher(std::uint32_t& left, std::uint32_t& right,
                                    std::uint32_t chainLeft, std::uint32_t chainRight)
{
    core_.Blowfish_decipher(left, right);
    left ^= chainLeft;
    right ^= chainRight;
}

void CBlowFishCBC::Decode(unsigned char* in, unsigned char* out, unsigned int length)
{
    std::uint32_t chainLeft = 0;
    std::uint32_t chainRight = 0;

    for (unsigned int offset = 0; offset < length; offset += kBlockSize) {
        std::uint32_t const cipherLeft = load_le(in + offset);
        std::uint32_t const cipherRight = load_le(in + offset + 4);

        std::uint32_t left = cipherLeft;
        std::uint32_t right = cipherRight;
        Blowfish_decipher(left, right, chainLeft, chainRight);

        store_le(out + offset, left);
        store_le(out + offset + 4, right);

        if (cbc_) {
            chainLeft = cipherLeft;
            chainRight = cipherRight;
        }
    }
}

unsigned int CBlowFishCBC::Decrypt(unsigned char* data, unsigned int length,
                                  unsigned char const* key, unsigned int keyLength, bool cbc)
{
    CBlowFishCBC context;
    context.Initialize(key, keyLength, cbc);
    context.Decode(data, data, length);
    return length;
}

} // namespace nav2
