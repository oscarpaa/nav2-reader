// CRSA.hpp - C++ implementation of the CRSA class.
//
// The libtomcrypt calls (rsa_import, rsa_encrypt_key_ex, rsa_verify_hash_ex,
// rsa_expmmod + pkcs_1_v1_5_decode) are mapped onto OpenSSL's RSA, which is
// more portable and is the backend available in this workspace.
#pragma once

#include <cstdint>
#include <memory>

namespace nav2 {

/// Public key blob as stored: DER bytes followed by their
/// length at offset 0x144.
struct TRSAPublicKey {
    static constexpr unsigned int kBufferSize = 0x144;

    unsigned char data[kBufferSize] = {};
    unsigned int length = 0;
};

/// Thin RAII wrapper around an RSA public key.
class CRSA {
public:
    CRSA();
    ~CRSA();

    CRSA(CRSA const&) = delete;
    CRSA& operator=(CRSA const&) = delete;

    /// Imports a DER-encoded public key.
    bool SetPublicKey(TRSAPublicKey const& key);

    /// Imports a DER-encoded key.
    bool SetKey(unsigned char const* data, unsigned int length);

    /// Size in bytes of the RSA modulus, or -1 (0xffffffff) when no key has
    /// been loaded.
    int GetEncryptedSize() const;

    /// PKCS#1 v1.5 public-key encryption.  `outLength` is in/out: capacity on
    /// entry, ciphertext size on success.
    bool Encrypt(unsigned char const* in, unsigned int inLength,
                 unsigned char* out, unsigned int& outLength);

    /// Verifies an MD5-PKCS#1 v1.5 signature against a 16-byte digest.
    bool Verify(unsigned char const* signature, int signatureLength,
                unsigned char* hash, int hashLength);

    /// PKCS#1 v1.5 public-key decryption (used to unwrap certificates).
    bool PublicDecrypt(unsigned char* in, unsigned int inLength,
                       unsigned char* out, unsigned int outLength);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace nav2
