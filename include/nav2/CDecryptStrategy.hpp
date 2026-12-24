// CDecryptStrategy.hpp - C++ implementation of the CDecryptStrategy class.
#pragma once

#include <cstdint>

namespace nav2 {

/// File/resource decryption dispatcher used by the NavCore map and POI code.
///
/// All functions receive `(key, keyLength, reserved, data, length)`:
///   - `key`/`keyLength`: symmetric key.
///   - `reserved`: unused by every implementation in this file (one caller
///     passes a file offset here); kept for signature fidelity.
///   - `data`/`length`: buffer to transform in place.
///
/// The enum values come from the switch in Decrypt(); the enumerator names
/// are not present in this file and are descriptive.
class CDecryptStrategy {
public:
    enum EDecryptType : std::uint32_t {
        kInvalid = 0,
        kNone = 1,
        kPoiRunningXor = 2,
        kBlowfishCbc = 3,
        kWordReversedBlowfish = 4, ///< REncDecUtils: byte-reversed Blowfish
        kResourceRunningXor = 5,
        kTtsServices = 6,
        kBifPassword = 7,
    };

    static int DecryptPOIRunningXor(unsigned char const* key, unsigned int keyLength,
                                    unsigned int reserved, unsigned char* data,
                                    unsigned int length);
    static int DecryptResourceRunningXor(unsigned char const* key, unsigned int keyLength,
                                         unsigned int reserved, unsigned char* data,
                                         unsigned int length);
    static int DecryptTTServices(unsigned char const* key, unsigned int keyLength,
                                 unsigned int reserved, unsigned char* data,
                                 unsigned int length);
    static int DecryptBifPassword(unsigned char const* key, unsigned int keyLength,
                                  unsigned int reserved, unsigned char* data,
                                  unsigned int length);
    static int EncryptBifPassword(unsigned char const* key, unsigned int keyLength,
                                  unsigned int reserved, unsigned char* data,
                                  unsigned int length);
    static int EncryptTTServices(unsigned char const* key, unsigned int keyLength,
                                 unsigned int reserved, unsigned char* data,
                                 unsigned int length);

    /// Returns 1 on success, 0 on failure or an unknown type.
    static int Decrypt(EDecryptType type, unsigned char const* key, unsigned int keyLength,
                       unsigned int reserved, unsigned char* data, unsigned int length);
    static int Encrypt(EDecryptType type, unsigned char const* key, unsigned int keyLength,
                       unsigned int reserved, unsigned char* data, unsigned int length);
};

} // namespace nav2
