// RProtectedGameFile.hpp - C++ implementation of the RProtectedGameFile class.
#pragma once

#include <array>
#include <cstdio>

namespace nav2 {

class Tdes;
class CFileTrackSystem;

/// Minimal view of the RGameFile base class.
class RGameFile {
public:
    RGameFile();
    virtual ~RGameFile();

    virtual int OpenRead(Tdes const& name, CFileTrackSystem* trackSystem);            // +0x08
    virtual int OpenWrite(Tdes const& name, CFileTrackSystem* trackSystem, int mode); // +0x0c
    virtual int Close();                                                             // +0x10
    virtual int Seek(int position);                                                  // +0x18
    virtual int Readn(void* data, int length);                                        // +0x1c
    virtual int ReadLine(unsigned char* line, int maxLength);                         // +0x20
    virtual int GetPosition();                                                       // +0x24
    virtual int GetFileLength();                                                     // +0x28
    virtual int Write(unsigned char const* data, int length);                        // +0x30
    virtual int WriteLine(unsigned char const* line);                                 // +0x34
    virtual int Flush();                                                             // +0x38

protected:
    std::FILE* file_ = nullptr;
};

/// Read-only file over DRM-protected game data.
///
/// The object wraps an already opened DRM content handle and caches one
/// decrypted 1 KiB block.  Reads are served from the cache when the requested
/// range lies inside it and otherwise refill the cache from the encrypted
/// file, decrypting it in place.  Writes are not supported.
class RProtectedGameFile : public RGameFile {
public:
    explicit RProtectedGameFile(void* const& contentHandle);
    ~RProtectedGameFile() override;

    RProtectedGameFile(RProtectedGameFile const&) = delete;
    RProtectedGameFile& operator=(RProtectedGameFile const&) = delete;

    int OpenWrite(Tdes const& name, CFileTrackSystem* trackSystem, int mode) override;
    int Write(unsigned char const* data, int length) override;
    int WriteLine(unsigned char const* line) override;
    int Flush() override;
    int GetFileLength() override;
    int GetPosition() override;
    int ReadLine(unsigned char* line, int maxLength) override;
    int Readn(void* data, int length) override;
    int Close() override;
    int OpenRead(Tdes const& name, CFileTrackSystem* trackSystem) override;

private:
    /// Size of the decrypted block cache (0x400 bytes).
    static constexpr int kBlockSize = 0x400;

    void* contentHandle_;                           // 0x24: DRM content handle
    std::array<unsigned char, kBlockSize> block_{}; // 0x28: decrypted block cache
    int blockOffset_ = -1;                          // 0x428: file offset of the cached block
    int blockLength_ = 0;                           // 0x42c: valid bytes in the cache
};

} // namespace nav2
