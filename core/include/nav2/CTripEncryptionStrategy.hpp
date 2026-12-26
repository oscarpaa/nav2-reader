// CTripEncryptionStrategy.hpp - C++ implementation of the CTripEncryptionStrategy class.
//
// Vtable @ 0x00a26e50, typeinfo @ 0x00a26e9c.  The constructor only clears
// bytes 0x00..0x0d, so the base object is 0x10 bytes:
//   +0x00  vptr
//   +0x04  8-byte symmetric key
//   +0x0c  16-bit key length (written by SetEncryptionKey)
#pragma once

#include <array>
#include <cstdint>

namespace nav2 {

struct CGameEnvironment;
struct TDRMRsaData;

/// Abstract base of the trip-file encryption strategies.
///
/// The concrete strategies add a scratch buffer (+0x10), its size (+0x14) and,
/// for the RSA variant, a CDRMManager pointer (+0x18).  The order of the
/// virtual functions below is inferred from the two indirect calls in the
/// implementation: +0x1c is GenerateEncryptionKey() and +0x20
/// EncryptEncKey().
class CTripEncryptionStrategy {
public:
    static constexpr unsigned int kKeyLength = 8;

    /// Returned by GetEncryptedEncryptionKey(): 8 key bytes plus checksum.
    static constexpr unsigned int kEncryptedKeyLength = 9;

    /// The function also NUL-terminates one byte past the returned length.
    static constexpr unsigned int kEncryptedKeyBufferSize = 10;

    CTripEncryptionStrategy();
    virtual ~CTripEncryptionStrategy();

    CTripEncryptionStrategy(CTripEncryptionStrategy const&) = delete;
    CTripEncryptionStrategy& operator=(CTripEncryptionStrategy const&) = delete;

    /// RSA export of the key.  The base implementation signals "unsupported".
    virtual int GetEncryptedEncryptionKey(TDRMRsaData** out);

    /// Symmetric export: key bytes, checksum and trailing NUL.
    /// `outLength` is unused by the implementation.
    virtual int GetEncryptedEncryptionKey(unsigned char* out, int outLength);

    /// Whether the stored key is non-zero.  The implementation masks the 32-bit word
    /// at +0x04 with 0xff00ffff, so it ignores the third key byte.
    virtual bool IsEncryptionKeyAvailable() const;

    virtual unsigned int Decrypt(unsigned char* data, unsigned int length) = 0;
    virtual unsigned int Encrypt(unsigned char* data, unsigned int length) = 0;

    virtual void GenerateEncryptionKey() = 0;

    virtual void EncryptEncKey(unsigned char* data, int length,
                               unsigned char const* key, int keyLength) = 0;
    virtual void DecryptEncKey(unsigned char* data, int length,
                               unsigned char const* key, int keyLength) = 0;

    /// Copies at most kKeyLength key bytes and stores the length at +0x0c.
    void SetEncryptionKey(unsigned char const* key, int length);

    /// Produces the encrypted file key in `out` (kEncryptedKeyBufferSize bytes).
    int CreateFileKeyEncryption(unsigned char* out);

    /// Factories used by the trip subsystem.  They return owning pointers to
    /// freshly built strategies with a generated key.
    static CTripEncryptionStrategy* ConstructTripEncryption(CGameEnvironment& environment);
    static CTripEncryptionStrategy* ConstructGILAEncryption(CGameEnvironment& environment);

protected:
    std::array<unsigned char, kKeyLength> key_{}; // +0x04
    std::uint16_t keyLength_ = 0;                 // +0x0c
};

} // namespace nav2
