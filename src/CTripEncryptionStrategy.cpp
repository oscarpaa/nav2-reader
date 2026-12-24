// CTripEncryptionStrategy.cpp - C++ implementation of the CTripEncryptionStrategy class.
#include "nav2/CTripEncryptionStrategy.hpp"

#include <algorithm>
#include <cstring>

#include "nav2/CTripEncryptionBlowFish.hpp"
#include "nav2/CTripEncryptionBlowFishRSA.hpp"

namespace nav2 {

namespace {

// Serialz::CalculateChecksum(unsigned char const*, unsigned int) @ 0x003d3378
// Sums the bytes with end-around carry.
unsigned char calculate_checksum(unsigned char const* data, unsigned int length)
{
    unsigned int sum = 0;
    for (unsigned int i = 0; i < length; ++i) {
        sum += data[i];
        if (sum > 0xff)
            sum = (sum & 0xff) + 1;
    }
    return static_cast<unsigned char>(sum & 0xff);
}

} // namespace

// CGameEnvironment is an engine object outside this class.  The DRM manager
// is obtained through the virtual at vtable offset 0xa4:
//   uVar2 = (**(code **)(*(int *)param_1 + 0xa4))(param_1);
// Only that accessor is needed by ConstructTripEncryption() below.
CDRMManager* GetDRMManager(CGameEnvironment& environment);

// CTripEncryptionStrategy::CTripEncryptionStrategy() @ 0x0037eb28
CTripEncryptionStrategy::CTripEncryptionStrategy() = default;

// CTripEncryptionStrategy::~CTripEncryptionStrategy()
//   complete-object destructor @ 0x0037ea50
//   deleting destructor        @ 0x0037eb60 (the implementation calls free(this))
CTripEncryptionStrategy::~CTripEncryptionStrategy() = default;

// CTripEncryptionStrategy::GetEncryptedEncryptionKey(TDRMRsaData**) @ 0x0037ea38
// The base strategy cannot export its key through RSA; the RSA variant
// overrides this.
int CTripEncryptionStrategy::GetEncryptedEncryptionKey(TDRMRsaData** out)
{
    (void)out;
    return 0;
}

// CTripEncryptionStrategy::GetEncryptedEncryptionKey(unsigned char*, int) @ 0x0037ea94
// Writes the 8-byte key, its checksum and a trailing NUL, then returns 9 (the
// NUL at [9] lies past the returned length).
int CTripEncryptionStrategy::GetEncryptedEncryptionKey(unsigned char* out, int outLength)
{
    static constexpr unsigned char kIv[4] = {0xf8, 0xff, 0x4a, 0x32};
    (void)outLength;

    std::memcpy(out, key_.data(), kKeyLength);
    unsigned char const checksum = calculate_checksum(out, kKeyLength);
    EncryptEncKey(out, static_cast<int>(kKeyLength), kIv, static_cast<int>(sizeof(kIv)));
    out[kEncryptedKeyLength] = 0;
    out[kKeyLength] = checksum;
    return static_cast<int>(kEncryptedKeyLength);
}

// CTripEncryptionStrategy::IsEncryptionKeyAvailable() const @ 0x0037ea70
bool CTripEncryptionStrategy::IsEncryptionKeyAvailable() const
{
    // The implementation loads the 32-bit word at +0x04 (little endian) and masks it
    // with 0xff00ffff, so the third key byte is ignored.
    std::uint32_t const word = static_cast<std::uint32_t>(key_[0])
                               | (static_cast<std::uint32_t>(key_[1]) << 8)
                               | (static_cast<std::uint32_t>(key_[2]) << 16)
                               | (static_cast<std::uint32_t>(key_[3]) << 24);
    return (word & 0xff00ffffU) != 0;
}

// CTripEncryptionStrategy::SetEncryptionKey(unsigned char const*, int)
// Inline in the implementation (symbol resolves to address 0), so no body
// was written.  The object layout gives 8 key bytes at +0x04 and a 16-bit
// length at +0x0c.
void CTripEncryptionStrategy::SetEncryptionKey(unsigned char const* key, int length)
{
    if (key == nullptr || length <= 0)
        return;

    unsigned int const count = std::min(static_cast<unsigned int>(length), kKeyLength);
    std::copy_n(key, count, key_.begin());
    keyLength_ = static_cast<std::uint16_t>(count);
}

// CTripEncryptionStrategy::CreateFileKeyEncryption(unsigned char*)
// Inline in the implementation (symbol resolves to address 0).  It is the
// symmetric export into a full-size buffer.
int CTripEncryptionStrategy::CreateFileKeyEncryption(unsigned char* out)
{
    return GetEncryptedEncryptionKey(out, static_cast<int>(kEncryptedKeyBufferSize));
}

// CTripEncryptionStrategy::ConstructTripEncryption(CGameEnvironment&) @ 0x0037ec84
CTripEncryptionStrategy* CTripEncryptionStrategy::ConstructTripEncryption(
    CGameEnvironment& environment)
{
    // The implementation builds a 0x1c-byte object: strategy + blowfish scratch
    // buffer + RSA layer.  It also preallocates the +0x10 buffer (initial size
    // read from _UNK_0037ecf0, unknown); the buffer grows lazily in
    // Encrypt()/Decrypt().
    auto* strategy = new CTripEncryptionBlowFishRSA(GetDRMManager(environment));
    strategy->GenerateEncryptionKey();
    return strategy;
}

// CTripEncryptionStrategy::ConstructGILAEncryption(CGameEnvironment&) @ 0x0037ecfc
CTripEncryptionStrategy* CTripEncryptionStrategy::ConstructGILAEncryption(CGameEnvironment&)
{
    // The implementation builds a 0x18-byte object (no RSA layer), preallocates the
    // +0x10 buffer (size from _UNK_0037ed48, unknown) and ignores the
    // environment argument.
    auto* strategy = new CTripEncryptionBlowFish();
    strategy->GenerateEncryptionKey();
    return strategy;
}

} // namespace nav2
