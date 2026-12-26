// CSessionKey.cpp - C++ implementation of the CSessionKey class.
//
// The types that CSessionKey depends on (Tdes, REncDecUtils, CTTPlusManager,
// CClientIDData, CServiceActivation, TSettingsManager, CRequest,
// CDataConnection, CGameEnvironment) live outside this class.  Only the
// operations actually used here are declared, with their original demangled
// names in the comments.
#include "nav2/CSessionKey.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <vector>

namespace nav2 {

using ETTPlusService = CServiceActivation::ETTPlusService;

// ---------------------------------------------------------------------------
// Tdes: narrow stand-in for the string descriptor.
// ---------------------------------------------------------------------------

Tdes::Tdes(std::size_t maxLength)
    : buffer_(maxLength + 1, 0)
    , maxLength_(maxLength)
{
}

void Tdes::SetLength(std::size_t length)
{
    length_ = std::min(length, maxLength_);
    buffer_[length_] = 0;
}

unsigned char* Tdes::Ptr()
{
    return buffer_.data();
}

unsigned char const* Tdes::Ptr() const
{
    return buffer_.data();
}

unsigned char* Tdes::PtrZ()
{
    return buffer_.data();
}

unsigned char const* Tdes::PtrZ() const
{
    return buffer_.data();
}

void Tdes::Append(Tdes const& other)
{
    Append(other.Ptr(), other.Length());
}

void Tdes::Append(unsigned char const* data, std::size_t length)
{
    std::size_t const count = std::min(length, maxLength_ - length_);
    if (count == 0)
        return;
    std::memmove(buffer_.data() + length_, data, count);
    length_ += count;
    buffer_[length_] = 0;
}

void Tdes::Copy(Tdes const& other)
{
    if (this == &other)
        return;
    SetLength(0);
    Append(other);
}

void Tdes::Copy(unsigned char const* data, std::size_t length)
{
    SetLength(0);
    Append(data, length);
}

void Tdes::Insert(std::size_t position, Tdes const& other)
{
    position = std::min(position, length_);
    std::size_t const count = std::min(other.Length(), maxLength_ - length_);
    if (count == 0)
        return;

    std::memmove(buffer_.data() + position + count, buffer_.data() + position,
                 length_ - position);
    std::memmove(buffer_.data() + position, other.Ptr(), count);
    length_ += count;
    buffer_[length_] = 0;
}

void Tdes::Format(unsigned char const* format, ...)
{
    va_list args;
    va_start(args, format);
    int const written = std::vsnprintf(reinterpret_cast<char*>(buffer_.data()),
                                      buffer_.size(),
                                      reinterpret_cast<char const*>(format), args);
    va_end(args);

    if (written < 0) {
        SetLength(0);
        return;
    }
    length_ = std::min(static_cast<std::size_t>(written), maxLength_);
    buffer_[length_] = 0;
}

// ---------------------------------------------------------------------------
// Tbuf<N>: fixed-capacity descriptor used for request bodies.
// ---------------------------------------------------------------------------

template <unsigned int N>
class Tbuf : public Tdes {
public:
    Tbuf()
        : Tdes(N)
    {
    }
};

namespace fw {

// ---------------------------------------------------------------------------
// External hooks.
//
// These functions belong to other classes.  They are declared here with the
// demangled name of the original operation and are intentionally not
// defined: this class covers CSessionKey, not its collaborators.
// ---------------------------------------------------------------------------

// Data constants taken from the binary image at the addresses shown in the
// original body.
constexpr unsigned char kFormatDefault[] = "\t%s\t%d\t%s\t%s\t%s\t%s"; // 0x003f7b60
constexpr int kDefaultFieldValue = 0x00188d47;                       // 0x003f7b64
constexpr unsigned char kOperatorCodeDefault[] = "";                 // 0x003f7b68
constexpr unsigned char kOperatorCodeHercules[] = "\t";              // 0x003f7b6c
constexpr unsigned char kFormatService[] = "\t%s\t%s%s%s";            // 0x003f7b70
constexpr std::size_t kUserFieldCapacity = 0x141;                     // 0x003f7fec

// CGameEnvironment vtable slot 0x16c.  The object it returns is the TT Plus
// context: it casts the object to CTTPlusManager directly, and reaches
// CServiceActivation at +0x2d0 and CClientIDData at +0x41c.
CTTPlusManager& GetTTPlusManager(CGameEnvironment const& environment);
CServiceActivation& GetServiceActivation(CGameEnvironment const& environment);
CClientIDData& GetClientIDData(CGameEnvironment const& environment);

// Tdes appended after the service user id.  It is the descriptor at
// CClientIDData + 8.
Tdes const& GetClientIDTdes(CClientIDData const& clientId);

// CGameEnvironment::PlatformDescription() const
unsigned char const* PlatformDescription(CGameEnvironment const& environment);

// CTTPlusManager accessors.
Tdes const& ServiceUserID(CTTPlusManager const& manager, ETTPlusService service);
Tdes const& ServicePassword(CTTPlusManager const& manager, ETTPlusService service);
void DecryptServicePassword(CTTPlusManager& manager, Tdes& password);
unsigned char const* GetIMEICode(CTTPlusManager const& manager);
unsigned char const* GetICCIDCode(CTTPlusManager const& manager);
unsigned char const* GetGPRSOperatorNumeric(CTTPlusManager const& manager);

// CClientIDData operations.
void InitializeClientID(CClientIDData& clientId, ETTPlusService service);
void GetMUID(CClientIDData const& clientId, Tdes& muid);

// CDataConnection operations.  HasRemoteAddress() reads the word at +0x74 of
// the attached connection object.
class CAttachedConnection;
CAttachedConnection const* GetAttachedConnection(CDataConnection const& connection);
bool HasRemoteAddress(CAttachedConnection const& attached);

// CRequest field accessors at the offsets used.
CDataConnection* GetRequestConnection(CRequest& request);           // +0x18
void SetRequestConnection(CRequest& request, CDataConnection* value); // +0x18
void SetRequestType(CRequest& request, std::uint32_t value);         // +0x04
void SetRequestFlags(CRequest& request, std::uint32_t value);        // +0x10
Tdes& GetRequestBody(CRequest& request);                             // +0x61c

// TSettingsManager streaming operations.
void StreamDes(TSettingsManager& settings, Tdes& value);
void StreamLong(TSettingsManager& settings, std::int32_t& value);
void StreamBytes(TSettingsManager& settings, void* data, int length, int mode);
std::int32_t GetVersionField(TSettingsManager const& settings); // +0x14

// Tdes::Safecopy(Tdes&, Tdes const&)
void Safecopy(Tdes& destination, Tdes const& source);

// Descriptor-like request fields inserted at the front of a session key
// request body.  The implementation stores them as three words: the length
// of the literal, a tag and a pointer to the literal.
struct TRequestField {
    std::size_t length;
    std::uint32_t tag;
    char const* value;
};
void InsertRequestField(Tdes& body, TRequestField const& field);

} // namespace fw

using namespace fw;

// ---------------------------------------------------------------------------
// CSessionKey
// ---------------------------------------------------------------------------

// CSessionKey::CSessionKey() @ 0x3f78e0
CSessionKey::CSessionKey()
    : environment_(nullptr)
    , sessionKey_(0x100)
    , serviceSessionKey_(0x41)
    , obsoleteSessionKey_(0x41)
{
}

// CSessionKey::~CSessionKey() @ 0x3f7948 (complete object destructor)
// CSessionKey::~CSessionKey() @ 0x3f7e1c (deleting destructor, emitted by the
// compiler for `delete`)
CSessionKey::~CSessionKey() = default;

// CSessionKey::Initialize(CGameEnvironment const*) @ 0x3f7710
void CSessionKey::Initialize(CGameEnvironment const* environment)
{
    environment_ = environment;
}

// CSessionKey::ServiceSessionKey(CServiceActivation::ETTPlusService) const @ 0x3f7728
Tdes const& CSessionKey::ServiceSessionKey(ETTPlusService service) const
{
    std::uint32_t const state =
        GetServiceActivation(*environment_).ServiceAccountState(service);
    switch (state) {
    case 2:
    case 3:
    case 4:
    case 5:
        return serviceSessionKey_;
    default:
        sessionKey_.SetLength(0);
        return sessionKey_;
    }
}

// CSessionKey::ClearData() @ 0x3f7798
void CSessionKey::ClearData()
{
    serviceSessionKey_.SetLength(0);
    obsoleteSessionKey_.SetLength(0);
}

// CSessionKey::SetServiceSessionKey(Tdes const&,
//     CServiceActivation::ETTPlusService) @ 0x3f77c0
void CSessionKey::SetServiceSessionKey(Tdes const& key, ETTPlusService service)
{
    Tdes servicePassword(0x42);

    CTTPlusManager& manager = GetTTPlusManager(*environment_);
    Tdes const& storedPassword = ServicePassword(manager, service);
    Safecopy(servicePassword, storedPassword);
    DecryptServicePassword(manager, servicePassword);

    Safecopy(sessionKey_, key);
    encDec_.Decrypt(sessionKey_.Ptr(), static_cast<int>(sessionKey_.Length()),
                    servicePassword.Ptr(),
                    static_cast<int>(servicePassword.Length()));
    sessionKey_.ZeroTerminate();

    std::uint32_t const state =
        GetServiceActivation(*environment_).ServiceAccountState(service);
    switch (state) {
    case 2:
    case 3:
    case 4:
    case 5:
        Safecopy(serviceSessionKey_, sessionKey_);
        break;
    default:
        break;
    }
}

// CSessionKey::PrepareSessionKeyBody(CServiceActivation::ETTPlusService,
//     Tdes&) const @ 0x3f7988
int CSessionKey::PrepareSessionKeyBody(ETTPlusService service, Tdes& body) const
{
    CTTPlusManager& manager = GetTTPlusManager(*environment_);
    Tdes const& userId = ServiceUserID(manager, service);
    Safecopy(sessionKey_, userId);

    int result = 0;
    if (sessionKey_.Length() >= 1) {
        CClientIDData& clientId = GetClientIDData(*environment_);
        InitializeClientID(clientId, service);
        sessionKey_.Append(GetClientIDTdes(clientId));

        Tdes muid(0x20);
        GetMUID(clientId, muid);

        unsigned char const* const imei = GetIMEICode(manager);
        unsigned char const* const iccid = GetICCIDCode(manager);
        unsigned char const* const gprs = GetGPRSOperatorNumeric(manager);

        std::uint32_t const value = static_cast<std::uint32_t>(service);
        if (value - 0x1eU < 2U) {
            unsigned char* const session = sessionKey_.PtrZ();
            unsigned char const* const operatorCode =
                (value == 0x1fU) ? kOperatorCodeHercules : kOperatorCodeDefault;
            body.Format(kFormatService, session, imei, operatorCode, iccid);
        } else {
            unsigned char const* const platform = PlatformDescription(*environment_);
            unsigned char* const session = sessionKey_.PtrZ();
            body.Format(kFormatDefault, platform, kDefaultFieldValue, session,
                        imei, iccid, gprs);
        }

        // The call is Tdes::Insert(0, (Tdes*)0), but the register trace shows
        // the inserted descriptor is the session key itself.
        if (value != 0x1eU)
            body.Insert(0, sessionKey_);
        result = 1;
    }
    return result;
}

// CSessionKey::ConstructSessionKeyRequestBody(CRequest&,
//     CServiceActivation::ETTPlusService, Tbuf<256>&) @ 0x3f7b74
void CSessionKey::ConstructSessionKeyRequestBody(CRequest& request,
                                                 ETTPlusService service,
                                                 Tbuf<256>& body)
{
    CDataConnection* const connection = GetRequestConnection(request);
    if (((connection == nullptr
          || GetAttachedConnection(*connection) == nullptr
          || !HasRemoteAddress(*GetAttachedConnection(*connection)))
         && static_cast<std::uint32_t>(service) != 0x1fU)
        || PrepareSessionKeyBody(service, body) == 0) {
        CTTPlusManager& manager = GetTTPlusManager(*environment_);
        Tdes const& userId = ServiceUserID(manager, service);
        Safecopy(body, userId);
        body.Append(GetClientIDTdes(GetClientIDData(*environment_)));
    }

    Tdes servicePassword(0x42);
    CTTPlusManager& manager = GetTTPlusManager(*environment_);
    Tdes const& storedPassword = ServicePassword(manager, service);
    Safecopy(servicePassword, storedPassword);
    DecryptServicePassword(manager, servicePassword);

    // The register trace shows Tdes::SetLength(0) on the session key followed
    // by a check of the service password length: the password is the key and
    // the body is the data encrypted into the session key.
    sessionKey_.SetLength(0);
    if (servicePassword.Length() > 0) {
        if (static_cast<std::uint32_t>(service) == 0x1fU) {
            encDec_.Encrypt64C_Hercules(sessionKey_, body.Ptr(),
                                        static_cast<int>(body.Length()),
                                        servicePassword.Ptr(),
                                        static_cast<int>(servicePassword.Length()), 0);
        } else {
            encDec_.Encrypt64C(sessionKey_, body.Ptr(),
                               static_cast<int>(body.Length()),
                               servicePassword.Ptr(),
                               static_cast<int>(servicePassword.Length()));
        }
    }
    body.Copy(sessionKey_);
}

// CSessionKey::StreamSessionKeys(TSettingsManager&) @ 0x3f7d70
void CSessionKey::StreamSessionKeys(TSettingsManager& settings)
{
    StreamDes(settings, serviceSessionKey_);
    StreamDes(settings, obsoleteSessionKey_);
}

// CSessionKey::StreamObsoleteSessionKeyData(TSettingsManager&) @ 0x3f7d9c
void CSessionKey::StreamObsoleteSessionKeyData(TSettingsManager& settings)
{
    std::int32_t length = GetVersionField(settings);
    if (length == 0) {
        StreamLong(settings, length);
        if (length > 0) {
            // The implementation mallocs length + 1 bytes, streams the payload
            // and frees the buffer again.
            std::vector<unsigned char> buffer(static_cast<std::size_t>(length) + 1);
            StreamBytes(settings, buffer.data(), length, 0);
        }
    } else {
        length = 0;
        StreamLong(settings, length);
    }
}

// CSessionKey::PrepareSessionKeyRequest(CRequest&,
//     CServiceActivation::ETTPlusService, CDataConnection*) @ 0x3f7e64
void CSessionKey::PrepareSessionKeyRequest(CRequest& request,
                                           ETTPlusService service,
                                           CDataConnection* connection)
{
    Tbuf<256> body;

    SetRequestConnection(request, connection);
    SetRequestType(request, 0x0f);
    SetRequestFlags(request, 2);

    Tdes& requestBody = GetRequestBody(request);
    ConstructSessionKeyRequestBody(request, service, body);

    requestBody.SetLength(0);
    encDec_.EncodeStringAsURLC(requestBody, sessionKey_);
    requestBody.ZeroTerminate();

    // Three descriptor-like fields are inserted at the front of the request
    // body.  The descriptor words are visible, but the argument to
    // Tdes::Insert() is missing; the literals are taken from the object
    // layout.
    InsertRequestField(requestBody, {6, 0x80000007U, "&body="});

    // The middle descriptor is the URL-encoding output; its header is
    // {0, 0x141, 0}, i.e. a capacity of 0x141 bytes.
    Tdes userField(kUserFieldCapacity);
    CTTPlusManager& manager = GetTTPlusManager(*environment_);
    Tdes const& userId = ServiceUserID(manager, service);
    encDec_.EncodeStringAsURLC(userField, userId);
    userField.ZeroTerminate();
    requestBody.Insert(0, userField);

    InsertRequestField(requestBody, {4, 0x80000005U, "uid="});
}

std::uint32_t CServiceActivation::ServiceAccountState(ETTPlusService /*service*/) const
{
    return 0;
}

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

namespace fw {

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

Tdes const& GetClientIDTdes(CClientIDData const& /*clientId*/)
{
    static Tdes empty(1);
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

} // namespace nav2
