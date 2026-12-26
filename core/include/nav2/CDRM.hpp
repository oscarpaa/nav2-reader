// CDRM.hpp - C++ implementation of the CDRM class.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "nav2/CEncryptionInfoMap.hpp"
#include "nav2/CRSA.hpp"

namespace nav2 {

/// Device code (0x24 bytes): 0x20 bytes of payload plus a length.
struct TDRMCode {
    static constexpr unsigned int kDataSize = 0x20;

    std::array<unsigned char, kDataSize> data{};
    std::uint32_t length = 0;
};

/// Result of CDRM::RsaEncrypt (0x0c bytes).
struct TDRMRsaData {
    std::uint32_t keyIndex = 0;          ///< 0x00
    std::vector<unsigned char> data;     ///< 0x08, size at 0x04
};

/// DRM content header (0x49c bytes).
struct TContentData {
    std::vector<unsigned char> path;              ///< 0x00  owned content path
    std::uint32_t field04 = 0;                    ///< 0x04
    int field08 = 0;                             ///< 0x08  content offset
    int field0c = 0;                             ///< 0x0c  content length
    std::array<unsigned char, 16> fileNameHash{}; ///< 0x10
    std::uint32_t minimumLength = 0;              ///< 0x20
    std::array<std::uint32_t, 27> revocationIds{}; ///< 0x24
    std::uint32_t revocationCount = 0;            ///< 0x90
    int keyIndex = 0;                            ///< 0x94
    std::array<unsigned char, 0x400> signature{}; ///< 0x98
    int signatureLength = 0;                      ///< 0x498

    /// Unsigned 32-bit word stored at byte offset `offset` of the payload.
    std::uint32_t word_at(std::size_t offset) const;
};

/// Decrypted certificate (0x9c bytes).
struct TCertificateData {
    std::uint32_t header = 0;                        ///< 0x00
    std::array<unsigned char, 0x98> decrypted{};     ///< 0x04

    std::uint32_t word_at(std::size_t offset) const;
    /// 16-byte key material (offset 0x08).
    unsigned char const* keyMaterial() const { return decrypted.data() + 4; }
    /// 16-byte MD5 digest (offset 0x18).
    unsigned char const* digest() const { return decrypted.data() + 0x14; }
};

struct TMetaFileData {
    std::array<unsigned char, 0x10> fileNameHash{};
    std::uint32_t minimumLength = 0;
    std::array<std::uint32_t, 0x1b> field14{};
    std::uint32_t field80 = 0;
    std::uint32_t keyIndex = 0;
    std::array<unsigned char, 0x400> signature{};
    std::uint32_t signatureLength = 0;
};

/// File-system interface the DRM engine is initialized with.  The object
/// stores four function pointers (vtable slots 0x00, 0x04, 0x08, 0x0c).
class TDRMCallbacks {
public:
    virtual ~TDRMCallbacks() = default;

    /// Reads a whole file (`path` + `suffix`) into `buffer`.  `length` is the
    /// buffer capacity on entry and the number of bytes read on success.
    virtual int ReadFile(char const* path, char const* suffix,
                         unsigned char* buffer, int& length) = 0;

    /// Opens `path`, returning an opaque handle and the file size.
    virtual int Open(char const* path, std::uintptr_t& handle, int& size) = 0;

    /// Reads `length` bytes at `offset` (-1 means the current position).
    virtual int Read(std::uintptr_t handle, int offset, void* buffer, int length) = 0;

    /// Closes a handle returned by Open.
    virtual int Close(std::uintptr_t& handle) = 0;
};

/// Result of CDRM::CreateContentInfo (0x1c bytes).
struct TContentInfo {
    std::uint32_t type = 0;        ///< 0x00
    unsigned char key[16] = {};    ///< 0x04
    std::uint32_t field14 = 0;     ///< 0x14
    std::uint32_t field18 = 0;     ///< 0x18
};

class CDRM {
public:
    enum class TPublicKeyType : unsigned int {
        kCertificate = 0, ///< rsacerpubmodulus table
        kDevice = 1,      ///< rsadspubmodulus table
    };

    explicit CDRM(TDRMCallbacks& callbacks);
    ~CDRM() = default;

    CDRM(CDRM const&) = delete;
    CDRM& operator=(CDRM const&) = delete;

    bool CheckV2Content(unsigned char const* path);

    /// Copies one of the 25 embedded DER public keys after validating the
    /// table CRC.  `index` must be below 25.
    bool GetPublicKey(TRSAPublicKey& key, TPublicKeyType type = TPublicKeyType::kCertificate,
                      unsigned int index = 0);

    bool VerifyRevocations(TContentData const& content, TCertificateData const& certificate);

    void RsaFree(std::unique_ptr<TDRMRsaData>& data);
    bool RsaEncrypt(unsigned char const* data, unsigned int length,
                    std::unique_ptr<TDRMRsaData>& out);

    bool VerifyContent(TContentData& content, unsigned char const* path,
                       unsigned int lengthLimit);

    int DecodeBlowfishKey(TCertificateData const& certificate, unsigned char const* path,
                          TDRMCode const& code, unsigned char (&key)[16]);

    bool LoadContentData(unsigned char const* path, TContentData& content);
    bool LoadCertificate(unsigned char const* path, unsigned char const* suffix,
                         TCertificateData& certificate);

    bool GetEncryptionParameters(unsigned char const* path, unsigned char (&key)[16],
                                 unsigned int& out1, unsigned int& out2);
    bool IsCertificateValid(unsigned char const* path);

    /// Caller owns the returned object (a malloc'ed block).
    std::unique_ptr<TContentInfo> CreateContentInfo(unsigned char const* path);

    bool HasCertificate(unsigned char const* path);
    void Clear();

    /// Three device codes are kept at +0x490, +0x4b4 and +0x4d8.
    void SetCode(unsigned int slot, TDRMCode const& code);

    bool ReadMetaData(unsigned char const* path, TMetaFileData& meta);
    bool CheckMetaIntegrity(TMetaFileData const& meta, unsigned char const* path,
                            unsigned int versionLimit);

private:
    TDRMCallbacks* callbacks_;
    CEncryptionInfoMap encryptionMap_;
    std::array<TDRMCode, 3> codes_{};
    std::array<std::uint32_t, 27> revocationList_{};
};

} // namespace nav2
