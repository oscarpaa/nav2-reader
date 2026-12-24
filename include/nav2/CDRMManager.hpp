// CDRMManager.hpp - C++ implementation of the CDRMManager class.
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "nav2/CDRM.hpp"

namespace nav2 {

class CGameUtils;
class RGameFile;
class RProtectedGameFile;

/// Minimal fixed-capacity string buffer (Tbuf<N>).
template <unsigned int N>
class Tbuf {
public:
    unsigned char const* Ptr() const { return data_; }
    unsigned char* Ptr() { return data_; }
    std::size_t Length() const { return length_; }
    void SetLength(std::size_t length) { length_ = length; }
    unsigned char const* ZeroTerminated() const { return data_; }

private:
    unsigned char data_[N + 1] = {};
    std::size_t length_ = 0;
};

/// Facade over the platform DRM engine.  The object holds a CGameUtils
/// pointer, a DRM context and four file-system callbacks.
class CDRMManager {
public:
    explicit CDRMManager(CGameUtils& gameUtils);
    ~CDRMManager();

    CDRMManager(CDRMManager const&) = delete;
    CDRMManager& operator=(CDRMManager const&) = delete;

    bool RsaFree(TDRMRsaData* data);
    bool RsaEncrypt(unsigned char const* data, unsigned int length, TDRMRsaData** out);
    bool Flush();

    bool HasCertificate(Tbuf<512> const& name);
    bool IsCertificateValid(Tbuf<512> const& name);

    void GetMediaID(unsigned char const* path, TDRMCode& code);
    void GetMachineID(TDRMCode& code);
    void GetDeviceID(TDRMCode& code);

    std::unique_ptr<RGameFile> ConstructFile(Tbuf<512> const& name);
    std::unique_ptr<RProtectedGameFile> ConstructProtectedFile(Tbuf<512> const& name);

private:
    struct Impl;
    CGameUtils* gameUtils_;
    std::unique_ptr<Impl> impl_;
};

} // namespace nav2
