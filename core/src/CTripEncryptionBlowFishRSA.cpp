// CTripEncryptionBlowFishRSA.cpp - C++ implementation of the CTripEncryptionBlowFishRSA class.
#include "nav2/CTripEncryptionBlowFishRSA.hpp"

#include <cstdint>

namespace nav2 {

// The TDRMRsaData is the RSA result block produced by
// CDRMManager::RsaEncrypt().  Only the word at +0x04 is read here; it is
// returned as the size of the encrypted key.
struct TDRMRsaData {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
};

// Narrow view of CDRMManager: only the RSA entry point used here.
struct CDRMManager {
    // CDRMManager::RsaEncrypt(unsigned char const*, unsigned int, TDRMRsaData**) @ 0x004adb70
    // Forwards to DRMRsaEncrypt(), the platform RSA implementation.
    void RsaEncrypt(unsigned char const* data, unsigned int length, TDRMRsaData** out);
};

CTripEncryptionBlowFishRSA::CTripEncryptionBlowFishRSA(CDRMManager* drmManager)
    : drmManager_(drmManager)
{
}

// CTripEncryptionBlowFishRSA::~CTripEncryptionBlowFishRSA()
//   deleting destructor        @ 0x0037eb84
//   complete-object destructor @ 0x0037ebc8
// Both free the inherited +0x10 scratch buffer and leave +0x18 untouched.
CTripEncryptionBlowFishRSA::~CTripEncryptionBlowFishRSA() = default;

// CTripEncryptionBlowFishRSA::GetEncryptedEncryptionKey(TDRMRsaData**) @ 0x0037ee64
int CTripEncryptionBlowFishRSA::GetEncryptedEncryptionKey(TDRMRsaData** out)
{
    drmManager_->RsaEncrypt(key_.data(), kKeyLength, out);
    return static_cast<int>((*out)->field04);
}

} // namespace nav2
