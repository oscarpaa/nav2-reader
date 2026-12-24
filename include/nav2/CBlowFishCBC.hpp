// CBlowFishCBC.hpp - C++ implementation of the CBlowFishCBC class.
//
// Here CBC layers on top of CBlowFish: chaining is a XOR before encryption and
// after decryption, and the key schedule is identical because it uses a zero
// chain.
#pragma once

#include <cstdint>

#include "nav2/CBlowFish.hpp"

namespace nav2 {

class CBlowFishCBC {
public:
    CBlowFishCBC() = default;

    /// `cbc` selects chaining; when false the class behaves as plain ECB.
    void Initialize(unsigned char const* key, unsigned int keyLength, bool cbc);

    void Blowfish_encipher(std::uint32_t& left, std::uint32_t& right,
                           std::uint32_t chainLeft, std::uint32_t chainRight);
    void Blowfish_decipher(std::uint32_t& left, std::uint32_t& right,
                           std::uint32_t chainLeft, std::uint32_t chainRight);

    /// Decrypts `length` bytes (multiple of 8) from `in` into `out`.
    /// `in` and `out` may alias.
    void Decode(unsigned char* in, unsigned char* out, unsigned int length);

    /// One-shot CBC decryption.  Returns `length`.
    static unsigned int Decrypt(unsigned char* data, unsigned int length,
                                unsigned char const* key, unsigned int keyLength, bool cbc);

private:
    CBlowFish core_;
    bool cbc_ = false;
};

} // namespace nav2
