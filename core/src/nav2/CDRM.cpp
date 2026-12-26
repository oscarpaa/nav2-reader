// CDRM.cpp - C++ implementation of the CDRM class.
#include "nav2/CDRM.hpp"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <iostream>
#include <filesystem>
#include <memory>

#include <openssl/evp.h>

#include "nav2/CBlowfish.hpp"

namespace nav2 {

namespace {

constexpr unsigned int kPublicKeyCount = 25;
constexpr unsigned int kPublicKeyStride = 0xa3;
constexpr unsigned int kPublicKeyLength = 0xa2;

// Encrypted RSA public-key tables (see the header of the .inc).
#include "key_data.inc"

constexpr unsigned char kMetaKeySalt[8] = {
    0x21, 0x7d, 0xcc, 0xbe, 0x01, 0xdd, 0x3c, 0x99,
};

std::uint32_t load32(void const* pointer)
{
    std::uint32_t value = 0;
    std::memcpy(&value, pointer, sizeof(value));
    return value;
}

std::size_t path_prefix_length(char const* path)
{
    char const* slash = std::strrchr(path, '/');
    return slash != nullptr ? static_cast<std::size_t>(slash - path) + 1 : 0;
}

char const* file_name(unsigned char const* path)
{
    char const* text = reinterpret_cast<char const*>(path);
    char const* slash = std::strrchr(text, '/');
    return slash != nullptr ? slash + 1 : text;
}

bool file_exists(std::string const& path)
{
    std::error_code error;
    return std::filesystem::exists(path, error);
}

/// MD5 through OpenSSL; it uses its own CMD5 class.
class Md5 {
public:
    Md5()
        : context_(EVP_MD_CTX_new())
    {
        EVP_DigestInit_ex(context_, EVP_md5(), nullptr);
    }

    ~Md5() { EVP_MD_CTX_free(context_); }

    Md5(Md5 const&) = delete;
    Md5& operator=(Md5 const&) = delete;

    void Update(void const* data, std::size_t length)
    {
        EVP_DigestUpdate(context_, data, length);
    }

    void Final(unsigned char* digest)
    {
        unsigned int length = 0;
        EVP_DigestFinal_ex(context_, digest, &length);
    }

private:
    EVP_MD_CTX* context_;
};

} // namespace

std::uint32_t TContentData::word_at(std::size_t offset) const
{
    switch (offset) {
    case 0x04: return field04;
    case 0x08: return static_cast<std::uint32_t>(field08);
    case 0x0c: return static_cast<std::uint32_t>(field0c);
    case 0x20: return minimumLength;
    case 0x90: return revocationCount;
    case 0x94: return static_cast<std::uint32_t>(keyIndex);
    case 0x498: return static_cast<std::uint32_t>(signatureLength);
    default: return 0;
    }
}

std::uint32_t TCertificateData::word_at(std::size_t offset) const
{
    if (offset == 0)
        return header;
    if (offset >= 4 && offset + 4 <= 4 + decrypted.size())
        return load32(decrypted.data() + (offset - 4));
    return 0;
}

CDRM::CDRM(TDRMCallbacks& callbacks)
    : callbacks_(&callbacks)
{
}

bool CDRM::CheckV2Content(unsigned char const* path)
{
    std::uintptr_t handle = 0;
    int size = 0;
    if (callbacks_->Open(reinterpret_cast<char const*>(path), handle, size) != 0)
        return false;

    char magic[5] = {};
    bool result = false;
    if (callbacks_->Read(handle, 0, magic, sizeof(magic)) == 0)
        result = std::memcmp(magic, "TTDRM", sizeof(magic)) == 0;

    callbacks_->Close(handle);
    return result;
}

bool CDRM::GetPublicKey(TRSAPublicKey& key, TPublicKeyType type, unsigned int index)
{
    if (index >= kPublicKeyCount)
        return false;

    if (type == TPublicKeyType::kCertificate) {
        unsigned char digest[16] = {};
        Md5 md5;
        md5.Update(kMetaKeySalt, sizeof(kMetaKeySalt));
        unsigned char indexByte = static_cast<unsigned char>(index);
        md5.Update(&indexByte, 1);
        md5.Final(digest);

        for (unsigned int i = 0; i < kPublicKeyLength; ++i)
            key.data[i] = static_cast<unsigned char>(digest[i & 0xf] ^ PubKeys2[index * kPublicKeyLength + i]);
        key.length = kPublicKeyLength;
        return true;
    }

    std::memcpy(key.data, PubKeys1 + index * kPublicKeyLength, kPublicKeyLength);
    key.length = kPublicKeyLength;
    return true;
}

bool CDRM::VerifyRevocations(TContentData const& content, TCertificateData const& certificate)
{
    bool result = true;

    for (std::uint32_t i = 0; i < content.revocationCount && i < 26 && result; ++i) {
        if (certificate.header == content.revocationIds[i])
            result = false;
    }

    // The certificate carries one pending revocation id.  The loop update of
    // the original list walk is missing, so only the head is applied.
    std::uint32_t const pending = certificate.word_at(0x2c);
    if (pending != 0) {
        std::uint32_t const id = certificate.word_at(0x30);
        if (id < revocationList_.size())
            revocationList_[id] = 1;
    }

    auto revoked = [this](std::uint32_t id) {
        return id < revocationList_.size() && revocationList_[id] != 0;
    };
    if (revoked(static_cast<std::uint32_t>(content.keyIndex)) || revoked(certificate.header))
        result = false;

    return result;
}

void CDRM::RsaFree(std::unique_ptr<TDRMRsaData>& data)
{
    data.reset();
}

bool CDRM::RsaEncrypt(unsigned char const* data, unsigned int length,
                      std::unique_ptr<TDRMRsaData>& out)
{
    if (data == nullptr || length == 0)
        return false;

    // The implementation picks index 0 when the first revocation slot is clear
    // and 0xffffffff otherwise (which GetPublicKey then rejects).
    unsigned int const keyIndex = revocationList_[0] == 0 ? 0 : 0xffffffffU;

    TRSAPublicKey publicKey;
    if (!GetPublicKey(publicKey, TPublicKeyType::kDevice, keyIndex))
        return false;

    CRSA rsa;
    if (!rsa.SetPublicKey(publicKey))
        return false;

    int const encryptedSize = rsa.GetEncryptedSize();
    if (encryptedSize < 0)
        return false;

    auto result = std::make_unique<TDRMRsaData>();
    result->keyIndex = keyIndex;
    result->data.resize(static_cast<std::size_t>(encryptedSize));

    unsigned int outLength = static_cast<unsigned int>(result->data.size());
    if (!rsa.Encrypt(data, length, result->data.data(), outLength))
        return false;

    result->data.resize(outLength);
    out = std::move(result);
    return true;
}

bool CDRM::VerifyContent(TContentData& content, unsigned char const* path,
                         unsigned int lengthLimit)
{
    std::uintptr_t handle = 0;
    int size = 0;
    if (callbacks_->Open(reinterpret_cast<char const*>(path), handle, size) != 0)
        return false;

    Md5 md5;
    bool ok = true;

    if (content.signatureLength != 0) {
        unsigned char byte = 0;
        if (callbacks_->Read(handle, content.signatureLength - 1, &byte, 1) != 0)
            ok = false;
        size -= content.signatureLength;
    }

    int remaining = size - static_cast<int>(content.revocationCount) - 4;
    std::array<unsigned char, 0x400> buffer{};
    while (ok && remaining > 0) {
        unsigned int const chunk =
            std::min<unsigned int>(static_cast<unsigned int>(remaining), buffer.size());
        if (callbacks_->Read(handle, -1, buffer.data(), static_cast<int>(chunk)) != 0) {
            ok = false;
            break;
        }
        md5.Update(buffer.data(), chunk);
        remaining -= static_cast<int>(chunk);
    }

    unsigned char digest[16] = {};
    md5.Final(digest);
    callbacks_->Close(handle);

    if (!ok)
        return false;

    TRSAPublicKey publicKey;
    if (!GetPublicKey(publicKey, TPublicKeyType::kCertificate,
                      static_cast<unsigned int>(content.keyIndex)))
        return false;

    CRSA rsa;
    if (!rsa.SetPublicKey(publicKey))
        return false;

    if (!rsa.Verify(content.signature.data(), content.signatureLength, digest, sizeof(digest)))
        return false;

    Md5 nameHash;
    nameHash.Update(file_name(path), std::strlen(file_name(path)));
    unsigned char expectedName[16] = {};
    nameHash.Final(expectedName);

    if (std::memcmp(content.fileNameHash.data(), expectedName, sizeof(expectedName)) != 0)
        return false;

    return content.minimumLength <= lengthLimit;
}

int CDRM::DecodeBlowfishKey(TCertificateData const& certificate, unsigned char const* path,
                            TDRMCode const& code, unsigned char (&key)[16])
{
    Md5 md5;
    if (path != nullptr) {
        char const* name = file_name(path);
        md5.Update(name, std::strlen(name));
    }
    md5.Update(code.data.data(), code.length);

    unsigned char digest[16] = {};
    md5.Final(digest);

    key[0] = static_cast<unsigned char>(digest[0] ^ certificate.keyMaterial()[0]);
    for (unsigned int i = 1; i < 16; ++i)
        key[i] = static_cast<unsigned char>(digest[i] ^ certificate.keyMaterial()[i]);

    Md5 check;
    check.Update(key, sizeof(key));
    unsigned char expected[16] = {};
    check.Final(expected);

    return std::memcmp(certificate.digest(), expected, sizeof(expected)) == 0 ? 1 : 0;
}

bool CDRM::LoadContentData(unsigned char const* path, TContentData& content)
{
    content = TContentData{};

    std::uintptr_t handle = 0;
    int size = 0;
    if (callbacks_->Open(reinterpret_cast<char const*>(path), handle, size) != 0)
        return false;

    char const* const textPath = reinterpret_cast<char const*>(path);
    content.field0c = size;

    char magic[5] = {};
    if (callbacks_->Read(handle, 0, magic, sizeof(magic)) != 0
        || std::memcmp(magic, "TTDRM", sizeof(magic)) != 0) {
        callbacks_->Close(handle);
        return false;
    }

    int offset = 5;
    int remaining = 3;
    bool headerOk = true;

    while (remaining > 0) {
        std::uint32_t type = 0;
        std::uint32_t length = 0;
        if (callbacks_->Read(handle, offset, &type, 4) != 0
            || callbacks_->Read(handle, offset + 4, &length, 4) != 0) {
            break;
        }
        offset += 8;

        bool counted = true;
        if (type == 2) {
            if (length != 4
                || callbacks_->Read(handle, offset, &content.field04, 4) != 0) {
                break;
            }
        } else if (type == 3) {
            content.field08 = offset;
        } else if (type == 1) {
            if (length > static_cast<std::uint32_t>(size - offset)) {
                headerOk = false;
                break;
            }

            std::size_t const prefix = path_prefix_length(textPath);
            std::vector<unsigned char> buffer(prefix + length + 1, 0);
            std::memcpy(buffer.data(), path, prefix);

            if (callbacks_->Read(handle, offset, buffer.data() + prefix,
                                 static_cast<int>(length))
                != 0) {
                headerOk = false;
                break;
            }

            if (!file_exists(reinterpret_cast<char const*>(buffer.data()))
                && buffer[prefix] != '.') {
                std::memmove(buffer.data(), buffer.data() + prefix, length + 1);
                buffer.resize(length + 1);
            }
            content.path = std::move(buffer);
        } else {
            counted = false;
        }

        if (counted && --remaining == 0)
            break;
        offset += static_cast<int>(length);
    }

    if (!headerOk) {
        callbacks_->Close(handle);
        content.path.clear();
        return false;
    }

    // Trailer: [hash][revocation ids][revocation count][key index][signature][signature length]
    int position = size - 4;
    if (callbacks_->Read(handle, position, &content.signatureLength, 4) != 0
        || content.signatureLength < 0 || content.signatureLength > 0x400) {
        callbacks_->Close(handle);
        content.path.clear();
        return false;
    }

    position = size - content.signatureLength - 12;
    if (position < 0
        || callbacks_->Read(handle, position, &content.revocationCount, 4) != 0
        || content.revocationCount >= 0x1c
        || callbacks_->Read(handle, position + 4, &content.keyIndex, 4) != 0
        || callbacks_->Read(handle, position + 8, content.signature.data(),
                            content.signatureLength)
               != 0) {
        callbacks_->Close(handle);
        content.path.clear();
        return false;
    }

    int const hashStart =
        position - static_cast<int>((content.revocationCount + 1) * 4) - 0x10;
    int const hashLength = static_cast<int>((content.revocationCount + 1) * 4) + 0x10;
    if (hashStart < 0
        || callbacks_->Read(handle, hashStart, content.fileNameHash.data(), hashLength)
               != 0) {
        callbacks_->Close(handle);
        content.path.clear();
        return false;
    }

    callbacks_->Close(handle);
    content.field0c = hashStart - content.field08;
    return true;
}

bool CDRM::LoadCertificate(unsigned char const* path, unsigned char const* suffix,
                           TCertificateData& certificate)
{
    certificate = TCertificateData{};

    std::array<unsigned char, 0x400> buffer{};
    int length = static_cast<int>(buffer.size());
    if (callbacks_->ReadFile(reinterpret_cast<char const*>(path),
                             reinterpret_cast<char const*>(suffix), buffer.data(), length)
        != 0) {
        return false;
    }
    if (length < 4)
        return false;

    certificate.header = load32(buffer.data());

    TRSAPublicKey publicKey;
    if (GetPublicKey(publicKey)) {
        CRSA rsa;
        if (rsa.SetPublicKey(publicKey)) {
            if (rsa.PublicDecrypt(buffer.data() + 4, static_cast<unsigned int>(length - 4),
                                  certificate.decrypted.data(),
                                  static_cast<unsigned int>(certificate.decrypted.size()))) {
                return true;
            }
        }
    }

    const struct {
        const unsigned char* data;
        unsigned int length;
    } dctKeys[] = {
        {Private12_8, static_cast<unsigned int>(sizeof(Private12_8))},
        {Private12_7, static_cast<unsigned int>(sizeof(Private12_7))},
    };
    for (const auto& key : dctKeys) {
        CRSA rsa;
        if (!rsa.SetKey(key.data, key.length))
            continue;
        TCertificateData candidate = certificate;
        if (rsa.PublicDecrypt(buffer.data() + 4, static_cast<unsigned int>(length - 4),
                              candidate.decrypted.data(),
                              static_cast<unsigned int>(candidate.decrypted.size()))) {
            certificate = candidate;
            return true;
        }
    }
    return false;
}

bool CDRM::GetEncryptionParameters(unsigned char const* path, unsigned char (&key)[16],
                                   unsigned int& out1, unsigned int& out2)
{
    TEncryptionInfoItem item;
    if (encryptionMap_.GetItem(path, item)) {
        auto revoked = [this](std::uint32_t id) {
            return id < revocationList_.size() && revocationList_[id] != 0;
        };
        if (item.field20 == 0 || revoked(item.field24) || revoked(item.field18))
            return false;

        std::memcpy(key, item.data, sizeof(key));
        out1 = item.field14;
        out2 = item.field18;
        return true;
    }

    TContentData content;
    bool const contentLoaded = LoadContentData(path, content);

    TCertificateData certificate;
    bool certificateLoaded = false;
    if (content.path.empty()) {
        certificateLoaded = LoadCertificate(
            path, reinterpret_cast<unsigned char const*>(".dct"), certificate);
        if (!certificateLoaded) {
            certificateLoaded = LoadCertificate(
                path, reinterpret_cast<unsigned char const*>(""), certificate);
        }
    } else {
        certificateLoaded = LoadCertificate(
            content.path.data(), reinterpret_cast<unsigned char const*>(""), certificate);
    }

    bool success = false;
    unsigned char derivedKey[16] = {};

    if (contentLoaded && certificateLoaded) {
        std::uint32_t const flags = certificate.word_at(0x04);
        TDRMCode const& code = (flags & 2) != 0   ? codes_[1]
                               : (flags & 4) != 0 ? codes_[2]
                                                 : codes_[0];

        unsigned char const* keyPath = content.path.empty() ? path : nullptr;
        success = DecodeBlowfishKey(certificate, keyPath, code, derivedKey) != 0
                  && VerifyContent(content, path, certificate.word_at(0x28))
                  && VerifyRevocations(content, certificate);
    }

    item = TEncryptionInfoItem{};
    item.name = reinterpret_cast<char const*>(path);
    if (success) {
        std::memcpy(item.data, derivedKey, sizeof(derivedKey));
        item.field14 = static_cast<std::uint32_t>(content.field08);
        item.field18 = content.field04;
        item.field1c = static_cast<std::uint32_t>(content.field0c);
        item.field24 = certificate.header;
        item.field28 = static_cast<std::uint32_t>(content.keyIndex);
        out1 = static_cast<unsigned int>(content.field08);
        out2 = static_cast<unsigned int>(content.field0c);
    }
    item.field20 = success ? 1U : 0U;
    encryptionMap_.AddItem(item);

    if (success)
        std::memcpy(key, derivedKey, sizeof(key));
    return success;
}

bool CDRM::IsCertificateValid(unsigned char const* path)
{
    unsigned char key[16] = {};
    unsigned int out1 = 0;
    unsigned int out2 = 0;
    return GetEncryptionParameters(path, key, out1, out2);
}

std::unique_ptr<TContentInfo> CDRM::CreateContentInfo(unsigned char const* path)
{
    auto info = std::make_unique<TContentInfo>();
    info->type = 0x87654321;

    if (!GetEncryptionParameters(path, info->key, info->field14, info->field18))
        return nullptr;
    return info;
}

bool CDRM::HasCertificate(unsigned char const* path)
{
    if (encryptionMap_.CheckItem(path))
        return true;

    std::string const base = reinterpret_cast<char const*>(path);
    if (file_exists(base + ".dct") || file_exists(base))
        return true;

    return CheckV2Content(path);
}

void CDRM::Clear()
{
    encryptionMap_.Empty();
    revocationList_.fill(0);
}

void CDRM::SetCode(unsigned int slot, TDRMCode const& code)
{
    if (slot < codes_.size())
        codes_[slot] = code;
}


bool CDRM::ReadMetaData(unsigned char const* path, TMetaFileData& meta)
{
    meta = TMetaFileData{};

    std::uintptr_t handle = 0;
    int size = 0;
    if (callbacks_->Open(reinterpret_cast<char const*>(path), handle, size) != 0)
        return false;

    int position = size - 4;
    if (callbacks_->Read(handle, position, &meta.signatureLength, 4) != 0 || meta.signatureLength >= 0x401) {
        callbacks_->Close(handle);
        return false;
    }

    position = (position - static_cast<int>(meta.signatureLength)) - 8;
    if (callbacks_->Read(handle, position, &meta.field80, 4) != 0) {
        callbacks_->Close(handle);
        return false;
    }

    int trailerStart = position - static_cast<int>(meta.field80) * 4;
    if (meta.field80 >= 0x1c) {
        callbacks_->Close(handle);
        return false;
    }

    if (callbacks_->Read(handle, position + 4, &meta.keyIndex, 4) != 0
        || callbacks_->Read(handle, position + 8, meta.signature.data(), static_cast<int>(meta.signatureLength)) != 0) {
        callbacks_->Close(handle);
        return false;
    }

    position = position + (-5 - static_cast<int>(meta.field80)) * 4;
    if (callbacks_->Read(handle, position, meta.fileNameHash.data(), 0x10) != 0
        || callbacks_->Read(handle, position + 0x10, &meta.minimumLength, 4) != 0) {
        callbacks_->Close(handle);
        return false;
    }

    if (meta.field80 > 0) {
        if (callbacks_->Read(handle, trailerStart, meta.field14.data(), static_cast<int>(meta.field80 * 4)) != 0) {
            callbacks_->Close(handle);
            return false;
        }
    }

    callbacks_->Close(handle);
    return true;
}

bool CDRM::CheckMetaIntegrity(TMetaFileData const& meta, unsigned char const* path,
                              unsigned int versionLimit)
{
    std::uintptr_t handle = 0;
    int size = 0;
    if (callbacks_->Open(reinterpret_cast<char const*>(path), handle, size) != 0)
        return false;

    Md5 md5;
    std::size_t remaining = static_cast<std::size_t>(size) - meta.signatureLength - 4;
    std::array<unsigned char, 0x400> buffer{};
    while (remaining > 0) {
        std::size_t chunk = remaining < buffer.size() ? remaining : buffer.size();
        if (callbacks_->Read(handle, -1, buffer.data(), static_cast<int>(chunk)) != 0) {
            callbacks_->Close(handle);
            return false;
        }
        md5.Update(buffer.data(), chunk);
        remaining -= chunk;
    }
    unsigned char digest[16] = {};
    md5.Final(digest);
    callbacks_->Close(handle);

    TRSAPublicKey publicKey;
    if (!GetPublicKey(publicKey, TPublicKeyType::kCertificate, meta.keyIndex & 0xff))
        return false;

    CRSA rsa;
    if (!rsa.SetPublicKey(publicKey))
        return false;

    if (!rsa.Verify(meta.signature.data(), static_cast<int>(meta.signatureLength), digest, 16))
        return false;

    Md5 nameMd5;
    char const* name = file_name(path);
    nameMd5.Update(name, std::strlen(name));
    unsigned char nameDigest[16] = {};
    nameMd5.Final(nameDigest);

    if (std::memcmp(meta.fileNameHash.data(), nameDigest, sizeof(nameDigest)) != 0)
        return false;

    if (versionLimit < meta.minimumLength)
        std::cerr << "DCT is too old for this map" << std::endl;

    return true;
}

} // namespace nav2
