// CDRMFileProvider.hpp - local file access for the CDRM engine.
#pragma once

#include <filesystem>
#include <memory>
#include <string>

#include "nav2/CDRM.hpp"

namespace nav2 {

/// Opens a DRM-protected file through CDRM using the local file system.
///
/// This is the reader-side equivalent of CDRMManager::ConstructFile(): it
/// provides the four TDRMCallbacks the engine needs and tries to derive the
/// content key of `path`.  When the file is not a TTDRM content container or
/// the device certificate is missing, Open() fails and LastError() explains
/// why.
class CDRMFileProvider {
public:
    CDRMFileProvider();
    ~CDRMFileProvider();

    CDRMFileProvider(CDRMFileProvider const&) = delete;
    CDRMFileProvider& operator=(CDRMFileProvider const&) = delete;

    /// Derives the DRM content info of `path`.
    bool Open(std::filesystem::path const& path);
    void Close();

    bool IsOpen() const;
    TContentInfo const* Info() const;
    CDRM& Engine();
    std::string const& LastError() const;

private:
    struct TImpl;
    std::unique_ptr<TImpl> impl_;
};

} // namespace nav2
