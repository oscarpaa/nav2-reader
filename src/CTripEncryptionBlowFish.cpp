// CTripEncryptionBlowFish.cpp - C++ implementation of the CTripEncryptionBlowFish class.
#include "nav2/CTripEncryptionBlowFish.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "nav2/CBlowFish.hpp"

namespace nav2 {

namespace {

// --- Platform helpers outside this class -------------------------------------
// They are implemented here so this file stays self-contained.

/// Full byte reversal of every 32-bit word.  The implementation spells it as
/// two masked shifts, which is equivalent to swapping bytes 0<->3 and 1<->2.
void reverse_word_bytes(unsigned char* data, unsigned int length)
{
    for (unsigned int offset = 0; offset + 4 <= length; offset += 4) {
        std::uint32_t word = 0;
        std::memcpy(&word, data + offset, sizeof(word));
        word = ((word & 0xff00ff00U) >> 8) | ((word & 0x00ff00ffU) << 8);
        word = (word >> 16) | (word << 16);
        std::memcpy(data + offset, &word, sizeof(word));
    }
}

// REncDecUtils::Encrypt(unsigned char*, int, unsigned char const*, int) @ 0x003e0d04
// Returns the number of bytes written (CBlowFish pads to a whole block).
// The loop rounds the length up to whole 32-bit words; block-aligned
// lengths behave identically here.
unsigned int rencdec_encrypt(unsigned char* data, unsigned int length,
                             unsigned char const* key, unsigned int keyLength)
{
    if (length == 0)
        return CBlowFish::Encrypt(data, length, key, keyLength);

    reverse_word_bytes(data, length);
    unsigned int const written = CBlowFish::Encrypt(data, length, key, keyLength);
    reverse_word_bytes(data, length);
    return written;
}

// REncDecUtils::Decrypt(unsigned char*, int, unsigned char const*, int) const @ 0x003e0c40
unsigned int rencdec_decrypt(unsigned char* data, unsigned int length,
                             unsigned char const* key, unsigned int keyLength)
{
    if ((length & 7U) != 0)
        return 0;

    if (length == 0)
        return CBlowFish::Decrypt(data, length, key, keyLength);

    reverse_word_bytes(data, length);
    unsigned int const written = CBlowFish::Decrypt(data, length, key, keyLength);
    reverse_word_bytes(data, length);
    return written;
}

// CRandom::Value() - the PRNG state lives in the engine, not in this
// class; std::rand() stands in for it.
std::uint16_t random_value()
{
    return static_cast<std::uint16_t>(std::rand());
}

} // namespace

CTripEncryptionBlowFish::CTripEncryptionBlowFish() = default;

// CTripEncryptionBlowFish::~CTripEncryptionBlowFish()
//   deleting destructor        @ 0x0037ec04
//   complete-object destructor @ 0x0037ec48
// Both free the +0x10 scratch buffer; std::vector does that here.
CTripEncryptionBlowFish::~CTripEncryptionBlowFish() = default;

// CTripEncryptionBlowFish::Encrypt(unsigned char*, unsigned int) @ 0x0037ed80
unsigned int CTripEncryptionBlowFish::Encrypt(unsigned char* data, unsigned int length)
{
    // The scratch buffer is sized to length + 1; callers pass block-aligned
    // data, so the codec never grows it.
    if (buffer_.size() < static_cast<std::size_t>(length))
        buffer_.resize(static_cast<std::size_t>(length) + 1);

    std::memcpy(buffer_.data(), data, length);
    unsigned int const written = rencdec_encrypt(buffer_.data(), length, key_.data(), kKeyLength);
    std::memcpy(data, buffer_.data(), written);
    return written;
}

// CTripEncryptionBlowFish::Decrypt(unsigned char*, unsigned int) @ 0x0037ee90
unsigned int CTripEncryptionBlowFish::Decrypt(unsigned char* data, unsigned int length)
{
    if (buffer_.size() < static_cast<std::size_t>(length))
        buffer_.resize(static_cast<std::size_t>(length) + 1);

    std::memcpy(buffer_.data(), data, length);
    unsigned int const written = rencdec_decrypt(buffer_.data(), length, key_.data(), kKeyLength);
    std::memcpy(data, buffer_.data(), written);
    return written;
}

// CTripEncryptionBlowFish::GenerateEncryptionKey() @ 0x0037ee14
void CTripEncryptionBlowFish::GenerateEncryptionKey()
{
    // Four 16-bit random values fill the 8-byte key, low byte first.
    for (unsigned int i = 0; i < kKeyLength; i += 2) {
        std::uint16_t const value = random_value();
        key_[i] = static_cast<unsigned char>(value);
        key_[i + 1] = static_cast<unsigned char>(value >> 8);
    }
}

// CTripEncryptionBlowFish::EncryptEncKey(unsigned char*, int, unsigned char const*, int) @ 0x0037ed68
void CTripEncryptionBlowFish::EncryptEncKey(unsigned char* data, int length,
                                            unsigned char const* key, int keyLength)
{
    // The implementation forwards to the embedded REncDecUtils object at +0x0e.
    rencdec_encrypt(data, static_cast<unsigned int>(length), key,
                    static_cast<unsigned int>(keyLength));
}

// CTripEncryptionBlowFish::DecryptEncKey(unsigned char*, int, unsigned char const*, int) @ 0x0037ed50
void CTripEncryptionBlowFish::DecryptEncKey(unsigned char* data, int length,
                                            unsigned char const* key, int keyLength)
{
    rencdec_decrypt(data, static_cast<unsigned int>(length), key,
                    static_cast<unsigned int>(keyLength));
}

} // namespace nav2
