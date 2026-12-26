// CSessionKey.hpp - C++ implementation of the CSessionKey class.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace nav2 {

// Dependent types.  Only the parts used by CSessionKey are declared
// here instead of pulling in a generated type header.
class CClientIDData;
class CDataConnection;
class CGameEnvironment;
class CRequest;
class CTTPlusManager;
class TSettingsManager;

template <unsigned int N>
class Tbuf;

/// ETTPlusService is nested inside CServiceActivation.  Enumerator names
/// were not present in the binary; the two values special-cased by CSessionKey
/// are named after their numeric value.
class CServiceActivation {
public:
    enum ETTPlusService : std::uint32_t {
        kService1e = 0x1e,
        kService1f = 0x1f,
    };

    /// CServiceActivation::ServiceAccountState(ETTPlusService) const @ 0x3f1420.
    /// Returns the account state; CSessionKey treats 2..5 as "valid".
    std::uint32_t ServiceAccountState(ETTPlusService service) const;
};

/// Narrow stand-in for the Tdes string descriptor.
///
/// The object is a 12-byte descriptor (buffer pointer, maximum length,
/// current length) whose buffer lives elsewhere.  This stand-in keeps the
/// same logical interface on top of a fixed-capacity byte buffer; the full
/// Tdes API is much larger and is not reproduced.
class Tdes {
public:
    explicit Tdes(std::size_t maxLength = 0);

    std::size_t MaxLength() const { return maxLength_; }
    std::size_t Length() const { return length_; }

    void SetLength(std::size_t length);

    unsigned char* Ptr();
    unsigned char const* Ptr() const;
    unsigned char* PtrZ();
    unsigned char const* PtrZ() const;

    void Append(Tdes const& other);
    void Append(unsigned char const* data, std::size_t length);
    void Copy(Tdes const& other);
    void Copy(unsigned char const* data, std::size_t length);
    void Insert(std::size_t position, Tdes const& other);

    /// printf-style formatting into this descriptor.
    void Format(unsigned char const* format, ...);

    /// The object keeps a terminating zero after the logical length.
    void ZeroTerminate() { buffer_[length_] = 0; }

    /// Debug assertion; a no-op in the release build.
    void SelfTest() const {}

private:
    std::vector<unsigned char> buffer_; ///< maxLength_ + 1 bytes
    std::size_t maxLength_ = 0;
    std::size_t length_ = 0;
};

/// Narrow interface of the URL/base64 crypto helper.  CSessionKey only
/// calls these four operations; their bodies belong to REncDecUtils, not
/// to this class.
class REncDecUtils {
public:
    // REncDecUtils::Decrypt(unsigned char*, int, unsigned char const*, int) const @ 0x3e0c40
    void Decrypt(unsigned char* data, int dataLength,
                 unsigned char const* key, int keyLength) const;

    // REncDecUtils::Encrypt64C(Tdes&, unsigned char const*, int,
    //                          unsigned char const*, int) const @ 0x3e1764
    void Encrypt64C(Tdes& out, unsigned char const* data, int dataLength,
                    unsigned char const* key, int keyLength) const;

    // REncDecUtils::Encrypt64C_Hercules(Tdes&, unsigned char const*, int,
    //                                   unsigned char const*, int, int) const @ 0x3e1608
    void Encrypt64C_Hercules(Tdes& out, unsigned char const* data, int dataLength,
                             unsigned char const* key, int keyLength,
                             int useBase64) const;

    // REncDecUtils::EncodeStringAsURLC(Tdes&, Tdes const&) const @ 0x3e0fa0
    void EncodeStringAsURLC(Tdes& out, Tdes const& in) const;
};

/// Per-service TT Plus session key storage and request builder.
///
/// The object starts with a vtable pointer for a base class that is not
/// modelled here.  Member offsets from the constructor/destructor:
///   +0x00  vtable / base class
///   +0x04  CGameEnvironment*
///   +0x08  Tdes session key        (max length 0x100)
///   +0x110 REncDecUtils
///   +0x114 Tdes service session key (max length 0x41)
///   +0x160 Tdes obsolete session key (max length 0x41)
class CSessionKey {
public:
    CSessionKey();
    ~CSessionKey();

    CSessionKey(CSessionKey const&) = delete;
    CSessionKey& operator=(CSessionKey const&) = delete;

    /// CSessionKey::Initialize(CGameEnvironment const*) @ 0x3f7710
    void Initialize(CGameEnvironment const* environment);

    /// CSessionKey::ServiceSessionKey(CServiceActivation::ETTPlusService) const @ 0x3f7728
    Tdes const& ServiceSessionKey(CServiceActivation::ETTPlusService service) const;

    /// CSessionKey::ClearData() @ 0x3f7798
    void ClearData();

    /// CSessionKey::SetServiceSessionKey(Tdes const&,
    ///     CServiceActivation::ETTPlusService) @ 0x3f77c0
    void SetServiceSessionKey(Tdes const& key,
                              CServiceActivation::ETTPlusService service);

    /// CSessionKey::PrepareSessionKeyBody(CServiceActivation::ETTPlusService,
    ///     Tdes&) const @ 0x3f7988
    int PrepareSessionKeyBody(CServiceActivation::ETTPlusService service, Tdes& body) const;

    /// CSessionKey::ConstructSessionKeyRequestBody(CRequest&,
    ///     CServiceActivation::ETTPlusService, Tbuf<256>&) @ 0x3f7b74
    void ConstructSessionKeyRequestBody(CRequest& request,
                                       CServiceActivation::ETTPlusService service,
                                       Tbuf<256>& body);

    /// CSessionKey::StreamSessionKeys(TSettingsManager&) @ 0x3f7d70
    void StreamSessionKeys(TSettingsManager& settings);

    /// CSessionKey::StreamObsoleteSessionKeyData(TSettingsManager&) @ 0x3f7d9c
    void StreamObsoleteSessionKeyData(TSettingsManager& settings);

    /// CSessionKey::PrepareSessionKeyRequest(CRequest&,
    ///     CServiceActivation::ETTPlusService, CDataConnection*) @ 0x3f7e64
    void PrepareSessionKeyRequest(CRequest& request,
                                  CServiceActivation::ETTPlusService service,
                                  CDataConnection* connection);

private:
    CGameEnvironment const* environment_ = nullptr; // 0x04

    // The const methods write through to the session key, so it is
    // mutable from C++'s point of view.
    mutable Tdes sessionKey_; // 0x08, maximum length 0x100

    REncDecUtils encDec_; // 0x110

    Tdes serviceSessionKey_;  // 0x114, maximum length 0x41
    Tdes obsoleteSessionKey_; // 0x160, maximum length 0x41
};

} // namespace nav2
