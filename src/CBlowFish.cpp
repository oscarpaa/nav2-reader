// CBlowFish.cpp - C++ implementation of the CBlowFish class.
//
// The standard P-array and S-boxes (hex digits of pi) are shared with the
// Nav2 reader implementation instead of being copied again.
#include "nav2/CBlowFish.hpp"

#include <algorithm>
#include <cstring>

namespace nav2 {

namespace {

// Defines kBlowfishP[18] and kBlowfishS[4][256].
#include "blowfish_tables.inc"

constexpr unsigned int kBlockSize = 8;
constexpr unsigned int kPWords = 18;
constexpr unsigned int kSBoxes = 4;
constexpr unsigned int kSBoxWords = 256;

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

CBlowFish::CBlowFish()
    : p_(new std::uint32_t[kPWords])
    , s_(new std::uint32_t[kSBoxes * kSBoxWords])
{
}

CBlowFish::~CBlowFish() = default;

std::uint32_t CBlowFish::F(std::uint32_t x) const
{
    return ((s_[(x >> 24)] + s_[kSBoxWords + ((x >> 16) & 0xFF)])
            ^ s_[2 * kSBoxWords + ((x >> 8) & 0xFF)])
           + s_[3 * kSBoxWords + (x & 0xFF)];
}

void CBlowFish::Blowfish_encipher(std::uint32_t& left, std::uint32_t& right)
{
    std::uint32_t l = left;
    std::uint32_t r = right;
    for (unsigned int i = 0; i < 16; ++i) {
        l ^= p_[i];
        r ^= F(l);
        std::swap(l, r);
    }
    std::swap(l, r);
    r ^= p_[16];
    l ^= p_[17];
    left = l;
    right = r;
}

void CBlowFish::Blowfish_decipher(std::uint32_t& left, std::uint32_t& right)
{
    std::uint32_t l = left;
    std::uint32_t r = right;
    for (unsigned int i = 17; i >= 2; --i) {
        l ^= p_[i];
        r ^= F(l);
        std::swap(l, r);
    }
    std::swap(l, r);
    r ^= p_[1];
    l ^= p_[0];
    left = l;
    right = r;
}

void CBlowFish::Initialize(unsigned char const* key, unsigned int keyLength)
{
    std::copy(std::begin(kBlowfishP), std::end(kBlowfishP), p_.get());
    for (unsigned int box = 0; box < kSBoxes; ++box) {
        std::copy(std::begin(kBlowfishS[box]), std::end(kBlowfishS[box]),
                  s_.get() + box * kSBoxWords);
    }

    unsigned int keyIndex = 0;
    for (unsigned int i = 0; i < kPWords; ++i) {
        std::uint32_t word = 0;
        for (unsigned int byte = 0; byte < 4; ++byte) {
            word = (word << 8) | key[keyIndex % keyLength];
            ++keyIndex;
        }
        p_[i] ^= word;
    }

    std::uint32_t left = 0;
    std::uint32_t right = 0;
    for (unsigned int i = 0; i < kPWords; i += 2) {
        Blowfish_encipher(left, right);
        p_[i] = left;
        p_[i + 1] = right;
    }
    for (unsigned int box = 0; box < kSBoxes; ++box) {
        for (unsigned int i = 0; i < kSBoxWords; i += 2) {
            Blowfish_encipher(left, right);
            s_[box * kSBoxWords + i] = left;
            s_[box * kSBoxWords + i + 1] = right;
        }
    }
}

unsigned int CBlowFish::GetOutputLength(unsigned int length)
{
    if ((length & 7) != 0)
        length = (length + 8) - (length & 7);
    return length;
}

unsigned int CBlowFish::Encode(unsigned char* in, unsigned char* out, unsigned int length)
{
    unsigned int const padded = GetOutputLength(length);
    unsigned int remaining = length;

    for (unsigned int offset = 0; offset < padded; offset += kBlockSize) {
        if (in == out) {
            // The implementation zero-fills the tail of the final block in place.
            if (remaining < kBlockSize) {
                std::memset(in + offset + remaining, 0, kBlockSize - remaining);
            }
        } else {
            unsigned int const copy = std::min(remaining, kBlockSize);
            std::memcpy(out + offset, in + offset, copy);
            std::memset(out + offset + copy, 0, kBlockSize - copy);
        }

        unsigned char* block = (in == out) ? in + offset : out + offset;
        std::uint32_t left = load_le(block);
        std::uint32_t right = load_le(block + 4);
        Blowfish_encipher(left, right);
        store_le(block, left);
        store_le(block + 4, right);

        remaining = remaining > kBlockSize ? remaining - kBlockSize : 0;
    }
    return padded;
}

void CBlowFish::Decode(unsigned char* in, unsigned char* out, unsigned int length)
{
    for (unsigned int offset = 0; offset < length; offset += kBlockSize) {
        if (in != out)
            std::memcpy(out + offset, in + offset, kBlockSize);

        unsigned char* block = out + offset;
        std::uint32_t left = load_le(block);
        std::uint32_t right = load_le(block + 4);
        Blowfish_decipher(left, right);
        store_le(block, left);
        store_le(block + 4, right);
    }
}

unsigned int CBlowFish::Decrypt(unsigned char* data, unsigned int length,
                               unsigned char const* key, unsigned int keyLength)
{
    CBlowFish context;
    context.Initialize(key, keyLength);
    context.Decode(data, data, length);
    return length;
}

unsigned int CBlowFish::Encrypt(unsigned char* data, unsigned int length,
                               unsigned char const* key, unsigned int keyLength)
{
    CBlowFish context;
    context.Initialize(key, keyLength);
    return context.Encode(data, data, length);
}

} // namespace nav2
