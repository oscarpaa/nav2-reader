// CTripEncryptionBlowFish.hpp - C++ implementation of the CTripEncryptionBlowFish class.
//
// Vtable @ 0x00a26e20, typeinfo @ 0x00a26df4.  It derives from
// CTripEncryptionStrategy and adds the in-place transformation buffer:
//   +0x10  scratch buffer pointer
//   +0x14  scratch buffer capacity
#pragma once

#include <vector>

#include "nav2/CTripEncryptionStrategy.hpp"

namespace nav2 {

/// Blowfish-based symmetric strategy.
///
/// The crypto primitives are the NavCore REncDecUtils codec, which surrounds
/// CBlowFish with a full byte reversal of every 32-bit word.  The strategy
/// keeps that codec object (byte offset 0xe); here it is provided as local
/// helpers in the .cpp.
class CTripEncryptionBlowFish : public CTripEncryptionStrategy {
public:
    CTripEncryptionBlowFish();
    ~CTripEncryptionBlowFish() override;

    CTripEncryptionBlowFish(CTripEncryptionBlowFish const&) = delete;
    CTripEncryptionBlowFish& operator=(CTripEncryptionBlowFish const&) = delete;

    unsigned int Encrypt(unsigned char* data, unsigned int length) override;
    unsigned int Decrypt(unsigned char* data, unsigned int length) override;

    void GenerateEncryptionKey() override;

    void EncryptEncKey(unsigned char* data, int length,
                       unsigned char const* key, int keyLength) override;
    void DecryptEncKey(unsigned char* data, int length,
                       unsigned char const* key, int keyLength) override;

private:
    /// +0x10 pointer and +0x14 capacity; the vector's size models
    /// the capacity because the buffer is never shrunk.
    std::vector<unsigned char> buffer_;
};

} // namespace nav2
