// CDecryptStrategy.cpp - C++ implementation of the CDecryptStrategy class.
#include "nav2/CDecryptStrategy.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cstdlib>

#include "nav2/CBlowFish.hpp"
#include "nav2/CBlowFishCBC.hpp"

namespace nav2 {

namespace {

// 95-character alphabet read at 0xa332d8 (pointer stored in
// UNK_0040caf8).  Used by the TTServices codec.
constexpr char kTtsAlphabet[] =
    R"tts(ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz1234567890 &?!,.:;~@#$%^*()_+-=][}{/><"'`|\)tts";
static_assert(sizeof(kTtsAlphabet) - 1 == 95, "TTS alphabet must have 95 entries");

constexpr unsigned int kTtsBase = 95;

int alphabet_index(unsigned char value)
{
    for (unsigned int i = 0; i < kTtsBase; ++i) {
        if (static_cast<unsigned char>(kTtsAlphabet[i]) == value)
            return static_cast<int>(i);
    }
    return -1;
}

/// Reverses each 32-bit word; REncDecUtils applies this around Blowfish so the
/// cipher sees big-endian words on a little-endian CPU.
void reverse_words(unsigned char* data, unsigned int length)
{
    for (unsigned int i = 0; i + 3 < length; i += 4) {
        unsigned char const b0 = data[i];
        unsigned char const b1 = data[i + 1];
        data[i] = data[i + 3];
        data[i + 1] = data[i + 2];
        data[i + 2] = b1;
        data[i + 3] = b0;
    }
}

/// Stand-in for the original CRandom_Value(): the original PRNG state lives
/// in the engine, not in this class.
unsigned int random_index(unsigned int bound)
{
    return static_cast<unsigned int>(std::rand()) % bound;
}

/// Stand-in for OSALTickCount(), which seeds the BifPassword header.
std::uint32_t tick_count()
{
    auto const ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    return static_cast<std::uint32_t>(ticks);
}

int decrypt_word_reversed(unsigned char* data, unsigned int length,
                          unsigned char const* key, unsigned int keyLength)
{
    if ((length & 7U) != 0)
        return 0;
    if (length == 0)
        return 0;
    reverse_words(data, length);
    unsigned int const result = CBlowFish::Decrypt(data, length, key, keyLength);
    reverse_words(data, length);
    return static_cast<int>(result);
}

void encrypt_word_reversed(unsigned char* data, unsigned int length,
                           unsigned char const* key, unsigned int keyLength)
{
    if (length == 0)
        return;
    reverse_words(data, length);
    CBlowFish::Encrypt(data, length, key, keyLength);
    reverse_words(data, length);
}

} // namespace

int CDecryptStrategy::DecryptPOIRunningXor(unsigned char const* key, unsigned int keyLength,
                                          unsigned int /*reserved*/, unsigned char* data,
                                          unsigned int length)
{
    if (keyLength == 0 || length == 0)
        return 0;

    // The implementation walks the buffer backwards; every byte is XORed with a key
    // byte and with the two plaintext bytes that follow it.
    for (unsigned int i = length - 1; i > 0; --i)
        data[i] ^= key[i % keyLength] ^ data[i - 1];
    data[0] ^= 0x80;
    return 1;
}

int CDecryptStrategy::DecryptResourceRunningXor(unsigned char const* key, unsigned int keyLength,
                                               unsigned int /*reserved*/, unsigned char* data,
                                               unsigned int length)
{
    if (keyLength == 0)
        return 0;

    for (unsigned int i = length; i > 1; --i)
        data[i - 1] ^= key[(i - 1) % keyLength] ^ data[i - 2];
    return 1;
}

int CDecryptStrategy::DecryptTTServices(unsigned char const* key, unsigned int keyLength,
                                        unsigned int /*reserved*/, unsigned char* data,
                                        unsigned int length)
{
    assert(length > 0);
    if (keyLength == 0 || length == 0)
        return 0;

    // Base-95 rolling codec.  `current` is the alphabet index of the code
    // character decoded at the previous step.
    for (unsigned int candidate = 0; candidate < kTtsBase; ++candidate) {
        if (static_cast<unsigned char>(kTtsAlphabet[candidate]) != data[length - 1])
            continue;

        int position = static_cast<int>(length) - 2;
        if (position >= 0) {
            int current = static_cast<int>(candidate);
            do {
                int const index = alphabet_index(data[position]);
                if (index < 0)
                    return 0;
                unsigned int const keyIndex = static_cast<unsigned int>(current) % keyLength;
                unsigned int const value =
                    (kTtsBase - key[keyIndex]) + static_cast<unsigned int>(index);
                current = static_cast<int>(value % kTtsBase);
                data[position] = static_cast<unsigned char>(kTtsAlphabet[current]);
                --position;
                current = index;
            } while (position >= 0);
        }
        data[length - 1] = 0;
        return 1;
    }
    return 0;
}

int CDecryptStrategy::DecryptBifPassword(unsigned char const* key, unsigned int keyLength,
                                        unsigned int /*reserved*/, unsigned char* data,
                                        unsigned int length)
{
    if (keyLength == 0)
        return 0;

    for (unsigned int i = length; i > 1; --i)
        data[i - 1] ^= key[(i - 1) % keyLength] ^ data[i - 2];
    return 1;
}

int CDecryptStrategy::EncryptBifPassword(unsigned char const* key, unsigned int keyLength,
                                        unsigned int /*reserved*/, unsigned char* data,
                                        unsigned int length)
{
    assert(length >= 4);
    if (keyLength == 0 || length < 4)
        return 0;

    std::uint32_t const tick = tick_count();
    data[0] = static_cast<unsigned char>(tick);
    data[1] = static_cast<unsigned char>(tick >> 8);
    data[2] = static_cast<unsigned char>(tick >> 16);
    data[3] = static_cast<unsigned char>(tick >> 24);

    for (unsigned int i = 1; i < length; ++i)
        data[i] ^= key[i % keyLength] ^ data[i - 1];
    return 1;
}

int CDecryptStrategy::EncryptTTServices(unsigned char const* key, unsigned int keyLength,
                                        unsigned int /*reserved*/, unsigned char* data,
                                        unsigned int length)
{
    assert(length > 0);
    if (keyLength == 0 || length == 0)
        return 0;

    int previous = static_cast<int>(random_index(kTtsBase));
    data[length - 1] = static_cast<unsigned char>(kTtsAlphabet[previous]);

    for (int position = static_cast<int>(length) - 2; position >= 0; --position) {
        int const index = alphabet_index(data[position]);
        if (index < 0)
            return 0;
        unsigned int const keyIndex = static_cast<unsigned int>(previous) % keyLength;
        unsigned int const value = key[keyIndex] + static_cast<unsigned int>(index);
        previous = static_cast<int>(value % kTtsBase);
        data[position] = static_cast<unsigned char>(kTtsAlphabet[previous]);
    }
    return 1;
}

int CDecryptStrategy::Decrypt(EDecryptType type, unsigned char const* key, unsigned int keyLength,
                              unsigned int reserved, unsigned char* data, unsigned int length)
{
    switch (type) {
    case kNone:
        return 1;
    case kPoiRunningXor:
        return DecryptPOIRunningXor(key, keyLength, reserved, data, length);
    case kBlowfishCbc:
        CBlowFishCBC::Decrypt(data, length, key, keyLength, true);
        return 1;
    case kWordReversedBlowfish:
        return decrypt_word_reversed(data, length, key, keyLength);
    case kResourceRunningXor:
        return DecryptResourceRunningXor(key, keyLength, reserved, data, length);
    case kTtsServices:
        return DecryptTTServices(key, keyLength, reserved, data, length);
    case kBifPassword:
        return DecryptBifPassword(key, keyLength, reserved, data, length);
    default:
        return 0;
    }
}

int CDecryptStrategy::Encrypt(EDecryptType type, unsigned char const* key, unsigned int keyLength,
                              unsigned int reserved, unsigned char* data, unsigned int length)
{
    switch (type) {
    default:
        return 0;
    case kWordReversedBlowfish:
        encrypt_word_reversed(data, length, key, keyLength);
        [[fallthrough]];
    case kNone:
        return 1;
    case kTtsServices:
        return EncryptTTServices(key, keyLength, reserved, data, length);
    case kBifPassword:
        return EncryptBifPassword(key, keyLength, reserved, data, length);
    }
}

} // namespace nav2
