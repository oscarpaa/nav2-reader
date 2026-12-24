// CTripEncryptionBlowFishRSA.hpp - C++ implementation of the CTripEncryptionBlowFishRSA class.
//
// Vtable @ 0x00a26d98, typeinfo @ 0x00a26dc8.  It derives from
// CTripEncryptionBlowFish and adds a non-owning DRM manager pointer:
//   +0x18  CDRMManager*
#pragma once

#include "nav2/CTripEncryptionBlowFish.hpp"

namespace nav2 {

struct CDRMManager;
struct TDRMRsaData;

/// Blowfish strategy that can additionally export its key through RSA.
class CTripEncryptionBlowFishRSA : public CTripEncryptionBlowFish {
public:
    explicit CTripEncryptionBlowFishRSA(CDRMManager* drmManager = nullptr);
    ~CTripEncryptionBlowFishRSA() override;

    CTripEncryptionBlowFishRSA(CTripEncryptionBlowFishRSA const&) = delete;
    CTripEncryptionBlowFishRSA& operator=(CTripEncryptionBlowFishRSA const&) = delete;

    using CTripEncryptionBlowFish::GetEncryptedEncryptionKey;

    /// RSA-encrypts the 8-byte symmetric key and returns the encrypted size.
    int GetEncryptedEncryptionKey(TDRMRsaData** out) override;

private:
    CDRMManager* drmManager_ = nullptr; // +0x18, not owned
};

} // namespace nav2
