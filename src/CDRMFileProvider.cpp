// CDRMFileProvider.cpp - local file access for the CDRM engine.
#include "nav2/CDRMFileProvider.hpp"

#include <cstring>
#include <fstream>

namespace nav2 {

namespace {

/// Plain file-system implementation of the callbacks CDRM registers with the
/// platform DRM engine.
class TLocalCallbacks final : public TDRMCallbacks {
public:
    int ReadFile(char const* path, char const* suffix,
                 unsigned char* buffer, int& length) override
    {
        std::string const full = std::string(path) + (suffix != nullptr ? suffix : "");
        std::ifstream in(full, std::ios::binary);
        if (!in)
            return -1;
        in.read(reinterpret_cast<char*>(buffer), length);
        length = static_cast<int>(in.gcount());
        return in.bad() ? -1 : 0;
    }

    int Open(char const* path, std::uintptr_t& handle, int& size) override
    {
        auto* stream = new std::ifstream(path, std::ios::binary);
        if (!*stream) {
            delete stream;
            return -1;
        }
        stream->seekg(0, std::ios::end);
        size = static_cast<int>(stream->tellg());
        stream->seekg(0, std::ios::beg);
        handle = reinterpret_cast<std::uintptr_t>(stream);
        return 0;
    }

    int Read(std::uintptr_t handle, int offset, void* buffer, int length) override
    {
        auto* stream = reinterpret_cast<std::ifstream*>(handle);
        if (offset >= 0)
            stream->seekg(offset);
        stream->read(static_cast<char*>(buffer), length);
        return stream->bad() ? -1 : 0;
    }

    int Close(std::uintptr_t& handle) override
    {
        delete reinterpret_cast<std::ifstream*>(handle);
        handle = 0;
        return 0;
    }
};

} // namespace

struct CDRMFileProvider::TImpl {
    TLocalCallbacks callbacks;
    CDRM engine{callbacks};
    std::unique_ptr<TContentInfo> info;
    std::string error;
};

CDRMFileProvider::CDRMFileProvider()
    : impl_(std::make_unique<TImpl>())
{
}

CDRMFileProvider::~CDRMFileProvider() = default;

bool CDRMFileProvider::Open(std::filesystem::path const& path)
{
    Close();

    std::error_code error;
    if (!std::filesystem::exists(path, error)) {
        impl_->error = "file not found: " + path.string();
        return false;
    }

    impl_->info = impl_->engine.CreateContentInfo(
        reinterpret_cast<unsigned char const*>(path.c_str()));
    if (!impl_->info) {
        impl_->error = "CDRM could not derive content info: not a TTDRM container, "
                       "or the device certificate/key is unavailable";
        return false;
    }
    return true;
}

void CDRMFileProvider::Close()
{
    impl_->info.reset();
    impl_->error.clear();
}

bool CDRMFileProvider::IsOpen() const
{
    return impl_->info != nullptr;
}

TContentInfo const* CDRMFileProvider::Info() const
{
    return impl_->info.get();
}

CDRM& CDRMFileProvider::Engine()
{
    return impl_->engine;
}

std::string const& CDRMFileProvider::LastError() const
{
    return impl_->error;
}

} // namespace nav2
