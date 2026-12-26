// CRSA.cpp - C++ implementation of the CRSA class.
//
// Backend note: the libtomcrypt calls are mapped one to one onto OpenSSL's
// low-level RSA API:
//   rsa_import          -> d2i_RSAPublicKey / d2i_PUBKEY
//   rsa_encrypt_key_ex  -> RSA_public_encrypt(RSA_PKCS1_PADDING)
//   rsa_verify_hash_ex  -> RSA_verify(NID_md5, ...)
//   rsa_exptmod + pkcs_1_v1_5_decode -> RSA_public_decrypt(RSA_PKCS1_PADDING)
//   mp_unsigned_bin_size-> RSA_size
//   rsa_free            -> RSA_free
#include "nav2/CRSA.hpp"

#include <openssl/evp.h>
#include <openssl/rsa.h>
#include <openssl/x509.h>

namespace nav2 {

struct CRSA::Impl {
    RSA* rsa = nullptr;
    bool valid = false;
};

CRSA::CRSA()
    : impl_(std::make_unique<Impl>())
{
}

CRSA::~CRSA()
{
    if (impl_->rsa != nullptr)
        RSA_free(impl_->rsa);
}

bool CRSA::SetKey(unsigned char const* data, unsigned int length)
{
    if (impl_->rsa != nullptr) {
        RSA_free(impl_->rsa);
        impl_->rsa = nullptr;
    }
    impl_->valid = false;

    if (data == nullptr || length == 0)
        return false;

    unsigned char const* der = data;
    RSA* rsa = d2i_RSAPublicKey(nullptr, &der, static_cast<long>(length));
    if (rsa == nullptr) {
        der = data;
        rsa = d2i_RSAPrivateKey(nullptr, &der, static_cast<long>(length));
    }
    if (rsa == nullptr) {
        der = data;
        EVP_PKEY* pkey = d2i_PUBKEY(nullptr, &der, static_cast<long>(length));
        if (pkey != nullptr) {
            rsa = EVP_PKEY_get1_RSA(pkey);
            EVP_PKEY_free(pkey);
        }
    }
    if (rsa == nullptr) {
        der = data;
        EVP_PKEY* pkey = d2i_AutoPrivateKey(nullptr, &der, static_cast<long>(length));
        if (pkey != nullptr) {
            rsa = EVP_PKEY_get1_RSA(pkey);
            EVP_PKEY_free(pkey);
        }
    }
    if (rsa == nullptr)
        return false;

    impl_->rsa = rsa;
    impl_->valid = true;
    return true;
}

bool CRSA::SetPublicKey(TRSAPublicKey const& key)
{
    return SetKey(key.data, key.length);
}

int CRSA::GetEncryptedSize() const
{
    if (!impl_->valid || impl_->rsa == nullptr)
        return -1;
    return RSA_size(impl_->rsa);
}

bool CRSA::Encrypt(unsigned char const* in, unsigned int inLength,
                   unsigned char* out, unsigned int& outLength)
{
    if (!impl_->valid || impl_->rsa == nullptr)
        return false;

    int const written = RSA_public_encrypt(static_cast<int>(inLength), in, out,
                                           impl_->rsa, RSA_PKCS1_PADDING);
    if (written < 0)
        return false;

    outLength = static_cast<unsigned int>(written);
    return true;
}

bool CRSA::Verify(unsigned char const* signature, int signatureLength,
                  unsigned char* hash, int hashLength)
{
    if (!impl_->valid || impl_->rsa == nullptr)
        return false;

    // The content signature is an MD5 digest (16 bytes in CDRM::VerifyContent).
    return RSA_verify(NID_md5, hash, static_cast<unsigned int>(hashLength),
                      signature, static_cast<unsigned int>(signatureLength),
                      impl_->rsa)
           == 1;
}

bool CRSA::PublicDecrypt(unsigned char* in, unsigned int inLength,
                         unsigned char* out, unsigned int outLength)
{
    if (!impl_->valid || impl_->rsa == nullptr)
        return false;

    int const written = RSA_public_decrypt(static_cast<int>(inLength), in, out,
                                           impl_->rsa, RSA_PKCS1_PADDING);
    return written >= 0 && static_cast<unsigned int>(written) <= outLength;
}

} // namespace nav2
