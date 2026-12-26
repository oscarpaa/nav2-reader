// CBlowFish.hpp - C++ implementation of the CBlowFish class.
#pragma once

#include <cstdint>
#include <memory>

namespace nav2 {

/// Plain Blowfish in ECB mode, as used by the NavCore crypto layer.
///
/// The P-array and the four S-boxes are stored in two heap blocks
/// (18 and 4 * 256 32-bit words) allocated by the constructor.  Byte buffers
/// are interpreted as little-endian 32-bit words, matching the ARM target.
class CBlowFish {
public:
    CBlowFish();
    ~CBlowFish();

    CBlowFish(CBlowFish const&) = delete;
    CBlowFish& operator=(CBlowFish const&) = delete;

    /// Expands `key` into the P-array and S-boxes (standard Blowfish key setup).
    void Initialize(unsigned char const* key, unsigned int keyLength);

    void Blowfish_encipher(std::uint32_t& left, std::uint32_t& right);
    void Blowfish_decipher(std::uint32_t& left, std::uint32_t& right);

    /// Rounds `length` up to the next multiple of 8 bytes.
    static unsigned int GetOutputLength(unsigned int length);

    /// Encrypts `length` bytes from `in` into `out`, zero-padding the last
    /// block.  Returns the padded length.  `in` and `out` may alias.
    unsigned int Encode(unsigned char* in, unsigned char* out, unsigned int length);

    /// Decrypts `length` bytes from `in` into `out`.  `length` must be a
    /// multiple of 8.  `in` and `out` may alias.
    void Decode(unsigned char* in, unsigned char* out, unsigned int length);

    /// One-shot helpers: build a temporary Blowfish context from `key`.
    /// Decrypt returns `length`; Encrypt returns the padded length.
    static unsigned int Decrypt(unsigned char* data, unsigned int length,
                                unsigned char const* key, unsigned int keyLength);
    static unsigned int Encrypt(unsigned char* data, unsigned int length,
                                unsigned char const* key, unsigned int keyLength);

private:
    std::uint32_t F(std::uint32_t x) const;

    std::unique_ptr<std::uint32_t[]> p_; // 18 words
    std::unique_ptr<std::uint32_t[]> s_; // 4 * 256 words
};

} // namespace nav2
