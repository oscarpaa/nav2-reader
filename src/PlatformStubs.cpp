// PlatformStubs.cpp - default stub implementations for platform hooks.
#include "nav2/CSessionKey.hpp"
#include "nav2/CDRMManager.hpp"
#include "nav2/CTripEncryptionStrategy.hpp"

#include <cstdint>
#include <cstring>

namespace nav2 {

std::uint32_t CServiceActivation::ServiceAccountState(ETTPlusService /*service*/) const
{
    return 0;
}

namespace fw {

class CAttachedConnection {};

struct TRequestField {
    std::size_t length;
    std::uint32_t tag;
    char const* value;
};

CTTPlusManager& GetTTPlusManager(CGameEnvironment const& environment)
{
    return *reinterpret_cast<CTTPlusManager*>(const_cast<CGameEnvironment*>(&environment));
}

CServiceActivation& GetServiceActivation(CGameEnvironment const& environment)
{
    return *reinterpret_cast<CServiceActivation*>(const_cast<CGameEnvironment*>(&environment));
}

CClientIDData& GetClientIDData(CGameEnvironment const& environment)
{
    return *reinterpret_cast<CClientIDData*>(const_cast<CGameEnvironment*>(&environment));
}

Tdes const& GetClientIDTdes(CClientIDData const& clientId)
{
    static Tdes empty(1);
    (void)clientId;
    return empty;
}

unsigned char const* PlatformDescription(CGameEnvironment const& /*environment*/)
{
    return reinterpret_cast<unsigned char const*>("");
}

Tdes const& ServiceUserID(CTTPlusManager const& /*manager*/, CServiceActivation::ETTPlusService /*service*/)
{
    static Tdes empty(1);
    return empty;
}

Tdes const& ServicePassword(CTTPlusManager const& /*manager*/, CServiceActivation::ETTPlusService /*service*/)
{
    static Tdes empty(1);
    return empty;
}

void DecryptServicePassword(CTTPlusManager& /*manager*/, Tdes& /*password*/) {}

unsigned char const* GetIMEICode(CTTPlusManager const& /*manager*/)
{
    return reinterpret_cast<unsigned char const*>("");
}

unsigned char const* GetICCIDCode(CTTPlusManager const& /*manager*/)
{
    return reinterpret_cast<unsigned char const*>("");
}

unsigned char const* GetGPRSOperatorNumeric(CTTPlusManager const& /*manager*/)
{
    return reinterpret_cast<unsigned char const*>("");
}

void InitializeClientID(CClientIDData& /*clientId*/, CServiceActivation::ETTPlusService /*service*/) {}

void GetMUID(CClientIDData const& /*clientId*/, Tdes& muid)
{
    muid.SetLength(0);
}

CAttachedConnection const* GetAttachedConnection(CDataConnection const& /*connection*/)
{
    return nullptr;
}

bool HasRemoteAddress(CAttachedConnection const& /*attached*/)
{
    return false;
}

CDataConnection* GetRequestConnection(CRequest& /*request*/)
{
    return nullptr;
}

void SetRequestConnection(CRequest& /*request*/, CDataConnection* /*value*/) {}

void SetRequestType(CRequest& /*request*/, std::uint32_t /*value*/) {}

void SetRequestFlags(CRequest& /*request*/, std::uint32_t /*value*/) {}

Tdes& GetRequestBody(CRequest& request)
{
    return *reinterpret_cast<Tdes*>(&request);
}

void StreamDes(TSettingsManager& /*settings*/, Tdes& /*value*/) {}

void StreamLong(TSettingsManager& /*settings*/, std::int32_t& /*value*/) {}

void StreamBytes(TSettingsManager& /*settings*/, void* /*data*/, int /*length*/, int /*mode*/) {}

std::int32_t GetVersionField(TSettingsManager const& /*settings*/)
{
    return 0;
}

void Safecopy(Tdes& destination, Tdes const& source)
{
    destination.Copy(source);
}

void InsertRequestField(Tdes& body, TRequestField const& field)
{
    if (field.value == nullptr || field.length == 0)
        return;
    Tdes tmp(field.length);
    tmp.Copy(reinterpret_cast<unsigned char const*>(field.value), field.length);
    body.Insert(0, tmp);
}

} // namespace fw

void REncDecUtils::Decrypt(unsigned char* /*data*/, int /*dataLength*/,
                           unsigned char const* /*key*/, int /*keyLength*/) const
{
}

void REncDecUtils::Encrypt64C(Tdes& out, unsigned char const* /*data*/, int /*dataLength*/,
                              unsigned char const* /*key*/, int /*keyLength*/) const
{
    out.SetLength(0);
}

void REncDecUtils::Encrypt64C_Hercules(Tdes& out, unsigned char const* /*data*/, int /*dataLength*/,
                                       unsigned char const* /*key*/, int /*keyLength*/,
                                       int /*useBase64*/) const
{
    out.SetLength(0);
}

void REncDecUtils::EncodeStringAsURLC(Tdes& out, Tdes const& in) const
{
    out.Copy(in);
}

CDRMManager* GetDRMManager(CGameEnvironment& /*environment*/)
{
    return nullptr;
}

std::uint32_t DRMContentSize(void* const& /*handle*/)
{
    return static_cast<std::uint32_t>(-1);
}

std::uint32_t DRMContentStartOffset(void* const& /*handle*/)
{
    return 0;
}

std::uint32_t DRMDecryptContent(void* const& /*handle*/, unsigned char* source,
                                unsigned char* destination, unsigned int length)
{
    if (destination != source && source != nullptr && destination != nullptr)
        std::memcpy(destination, source, length);
    return 0;
}

std::uint32_t DRMReleaseContentHandle(void*& handle)
{
    handle = nullptr;
    return 0;
}

} // namespace nav2
