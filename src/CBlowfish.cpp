// CBlowfish.cpp - C++ implementation of the CBlowfish class.
#include "nav2/CBlowfish.hpp"

#include <cstdint>

namespace nav2 {

namespace {

constexpr char kIv[] = "tomtomiv";

std::uint32_t byte_swap(std::uint32_t value)
{
    return ((value >> 24) & 0xFF) | ((value >> 8) & 0xFF00) | ((value << 8) & 0xFF0000)
           | (value << 24);
}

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

void CBlowfish::Initialize(unsigned char const (&key)[16])
{
    core_.Initialize(key, 16);
    for (unsigned int i = 0; i < iv_.size(); ++i)
        iv_[i] = static_cast<unsigned char>(kIv[i]);
    pad_.fill(0);
    padLength_ = 0;
    valid_ = true;
}

bool CBlowfish::Process(unsigned char* in, unsigned char* out, unsigned int length)
{
    if (!valid_)
        return false;

    // CFB-64 as implemented by libtomcrypt: the ciphertext byte fills the IV
    // in place and the keystream block is regenerated every 8 bytes.
    for (unsigned int i = 0; i < length; ++i) {
        if (padLength_ == 0) {
            std::uint32_t left = load_le(iv_.data());
            std::uint32_t right = load_le(iv_.data() + 4);
            left = byte_swap(left);
            right = byte_swap(right);
            core_.Blowfish_encipher(left, right);
            left = byte_swap(left);
            right = byte_swap(right);
            store_le(pad_.data(), left);
            store_le(pad_.data() + 4, right);
        }

        unsigned char const cipher = in[i];
        out[i] = cipher ^ pad_[padLength_];
        iv_[padLength_] = cipher;
        padLength_ = (padLength_ + 1) % iv_.size();
    }
    return true;
}

void CBlowfish::Done()
{
    valid_ = false;
}

} // namespace nav2
