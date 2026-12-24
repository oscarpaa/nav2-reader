// CDRMManager.cpp - C++ implementation of the CDRMManager class.
#include "nav2/CDRMManager.hpp"

#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

#include "nav2/RProtectedGameFile.hpp"

namespace nav2 {

namespace fw {

void* DRMInitialize(TDRMCallbacks* /*callbacks*/)
{
    return nullptr;
}

void DRMFinalize(void* /*context*/) {}

bool DRMHasCertificate(void* /*context*/, unsigned char const* /*name*/)
{
    return false;
}

bool DRMIsCertificateValid(void* /*context*/, unsigned char const* /*name*/,
                           TDRMCode const& /*deviceId*/, TDRMCode const& /*machineId*/,
                           TDRMCode const& /*mediaId*/)
{
    return false;
}

bool DRMRsaFree(void* /*context*/, TDRMRsaData* data)
{
    delete data;
    return true;
}

bool DRMRsaEncrypt(void* /*context*/, unsigned char const* /*data*/, unsigned int /*length*/,
                   TDRMRsaData** out)
{
    if (out != nullptr)
        *out = nullptr;
    return false;
}

bool DRMClear(void* /*context*/)
{
    return true;
}

void* DRMGetContentHandle(void* /*context*/, unsigned char const* /*name*/,
                          TDRMCode const& /*deviceId*/, TDRMCode const& /*machineId*/,
                          TDRMCode const& /*mediaId*/)
{
    return nullptr;
}

class CPDDiskManager {
public:
    int GetId(unsigned char const* /*path*/, unsigned char* buffer, std::size_t& length)
    {
        if (buffer != nullptr && length > 0)
            buffer[0] = 0;
        length = 0;
        return -1;
    }
};

class CPDDevice {
public:
    static CPDDevice& Instance()
    {
        static CPDDevice instance;
        return instance;
    }

    CPDDiskManager& DiskManager()
    {
        static CPDDiskManager manager;
        return manager;
    }

    int GetDeviceId(unsigned char* buffer, std::size_t& length)
    {
        if (buffer != nullptr && length > 0)
            buffer[0] = 0;
        length = 0;
        return -1;
    }
};

void CActivation_MakeDeviceCode(unsigned char* /*deviceId*/, unsigned char* /*code*/) {}

void Serialz_RemoveSpaces(unsigned char* text)
{
    if (text == nullptr)
        return;
    unsigned char* write = text;
    for (unsigned char* read = text; *read != 0; ++read) {
        if (*read != ' ')
            *write++ = *read;
    }
    *write = 0;
}

} // namespace fw

namespace {

/// Local file-system implementation of the four callbacks registered with
/// DRMInitialize.
class PlatformCallbacks final : public TDRMCallbacks {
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
        std::error_code error;
        auto const fileSize = std::filesystem::file_size(path, error);
        size = error ? 0 : static_cast<int>(fileSize);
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

std::string text_of(Tbuf<512> const& value)
{
    return std::string(reinterpret_cast<char const*>(value.ZeroTerminated()));
}

} // namespace

struct CDRMManager::Impl {
    PlatformCallbacks callbacks;
    void* context = nullptr;
};

CDRMManager::CDRMManager(CGameUtils& gameUtils)
    : gameUtils_(&gameUtils)
    , impl_(std::make_unique<Impl>())
{
    impl_->context = fw::DRMInitialize(&impl_->callbacks);
}

CDRMManager::~CDRMManager()
{
    fw::DRMFinalize(impl_->context);
}

bool CDRMManager::RsaFree(TDRMRsaData* data)
{
    return fw::DRMRsaFree(impl_->context, data);
}

bool CDRMManager::RsaEncrypt(unsigned char const* data, unsigned int length, TDRMRsaData** out)
{
    return fw::DRMRsaEncrypt(impl_->context, data, length, out);
}

bool CDRMManager::Flush()
{
    return fw::DRMClear(impl_->context);
}

bool CDRMManager::HasCertificate(Tbuf<512> const& name)
{
    return fw::DRMHasCertificate(impl_->context, name.ZeroTerminated());
}

bool CDRMManager::IsCertificateValid(Tbuf<512> const& name)
{
    TDRMCode deviceId;
    TDRMCode machineId;
    TDRMCode mediaId;

    GetDeviceID(deviceId);
    GetMachineID(machineId);
    GetMediaID(name.ZeroTerminated(), mediaId);

    return fw::DRMIsCertificateValid(impl_->context, name.ZeroTerminated(),
                                     deviceId, machineId, mediaId);
}

void CDRMManager::GetMediaID(unsigned char const* path, TDRMCode& code)
{
    std::array<unsigned char, TDRMCode::kDataSize> buffer{};
    std::size_t length = buffer.size();

    fw::CPDDevice::Instance().DiskManager().GetId(path, buffer.data(), length);

    length = std::min<std::size_t>(length, code.data.size());
    std::memcpy(code.data.data(), buffer.data(), length);
    code.length = static_cast<std::uint32_t>(length);
}

void CDRMManager::GetMachineID(TDRMCode& code)
{
    std::array<unsigned char, TDRMCode::kDataSize> buffer{};
    std::size_t length = buffer.size();

    fw::CPDDevice::Instance().GetDeviceId(buffer.data(), length);

    length = std::min<std::size_t>(length, code.data.size());
    std::memcpy(code.data.data(), buffer.data(), length);
    code.length = static_cast<std::uint32_t>(length);
}

void CDRMManager::GetDeviceID(TDRMCode& code)
{
    // The device code is masked: a ten-asterisk prefix is filled by
    // CActivation::MakeDeviceCode, spaces are stripped and the result is
    // copied into the TDRMCode.
    std::array<unsigned char, TDRMCode::kDataSize> deviceId{};
    std::size_t deviceIdLength = deviceId.size();

    std::array<unsigned char, TDRMCode::kDataSize> text{};
    std::memcpy(text.data(), "**********", 11);

    if (fw::CPDDevice::Instance().GetDeviceId(deviceId.data(), deviceIdLength) != 0) {
        fw::CActivation_MakeDeviceCode(deviceId.data(), text.data());
        text.back() = 0;
        fw::Serialz_RemoveSpaces(text.data());
    }

    std::size_t const length = std::strlen(reinterpret_cast<char const*>(text.data()));
    std::memcpy(code.data.data(), text.data(), std::min(length, code.data.size()));
    code.length = static_cast<std::uint32_t>(length);
}

std::unique_ptr<RProtectedGameFile> CDRMManager::ConstructProtectedFile(Tbuf<512> const& name)
{
    std::string const path = text_of(name);

    TDRMCode deviceId;
    TDRMCode machineId;
    TDRMCode mediaId;
    GetDeviceID(deviceId);
    GetMachineID(machineId);
    GetMediaID(reinterpret_cast<unsigned char const*>(path.c_str()), mediaId);

    void* handle = fw::DRMGetContentHandle(impl_->context,
                                           reinterpret_cast<unsigned char const*>(path.c_str()),
                                           deviceId, machineId, mediaId);
    if (handle == nullptr)
        return nullptr;

    return std::make_unique<RProtectedGameFile>(handle);
}

std::unique_ptr<RGameFile> CDRMManager::ConstructFile(Tbuf<512> const& name)
{
    if (!HasCertificate(name))
        return std::make_unique<RGameFile>();
    return ConstructProtectedFile(name);
}

} // namespace nav2
