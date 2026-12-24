// RProtectedGameFile.cpp - C++ implementation of the RProtectedGameFile class.
#include "nav2/RProtectedGameFile.hpp"

#include <cstdint>
#include <cstring>

namespace nav2 {

std::uint32_t DRMContentSize(void* const& handle);
std::uint32_t DRMContentStartOffset(void* const& handle);
std::uint32_t DRMDecryptContent(void* const& handle, unsigned char* source,
                                unsigned char* destination, unsigned int length);
std::uint32_t DRMReleaseContentHandle(void*& handle);

// RProtectedGameFile::RProtectedGameFile(void* const&) @ 0x4ae8c0
//
// The implementation also stores -1 in 0x428 here and leaves 0x42c untouched; the
// latter is zero-initialised by the member initialiser for defined behaviour.
RProtectedGameFile::RProtectedGameFile(void* const& contentHandle)
    : contentHandle_(contentHandle)
{
}

// RProtectedGameFile::~RProtectedGameFile() @ 0x4ae860 (D1), 0x4ae88c (D0)
//
// The deleting variant (D0) additionally frees `this`; C++ emits both from the
// single virtual destructor.
RProtectedGameFile::~RProtectedGameFile()
{
    DRMReleaseContentHandle(contentHandle_);
}

// RProtectedGameFile::OpenWrite(Tdes const&, CFileTrackSystem*, int) @ 0x4ae450
int RProtectedGameFile::OpenWrite(Tdes const& /*name*/, CFileTrackSystem* /*trackSystem*/,
                                  int /*mode*/)
{
    return -1;
}

// RProtectedGameFile::Write(unsigned char const*, int) @ 0x4ae468
int RProtectedGameFile::Write(unsigned char const* /*data*/, int /*length*/)
{
    return -1;
}

// RProtectedGameFile::WriteLine(unsigned char const*) @ 0x4ae480
int RProtectedGameFile::WriteLine(unsigned char const* /*line*/)
{
    return -1;
}

// RProtectedGameFile::Flush() @ 0x4ae498
int RProtectedGameFile::Flush()
{
    return 1;
}

// RProtectedGameFile::GetFileLength() @ 0x4ae4b0
int RProtectedGameFile::GetFileLength()
{
    // DRMContentSize returns the plaintext length, or -1 for an invalid handle.
    // The implementation clamps that with `bic r0, r0, r0, asr #31`.
    int const size = static_cast<int>(DRMContentSize(contentHandle_));
    return size < 0 ? 0 : size;
}

// RProtectedGameFile::GetPosition() @ 0x4ae4c8
int RProtectedGameFile::GetPosition()
{
    int const position = RGameFile::GetPosition();
    int const fileLength = GetFileLength();
    return fileLength < position ? fileLength : position;
}

// RProtectedGameFile::ReadLine(unsigned char*, int) @ 0x4ae514
int RProtectedGameFile::ReadLine(unsigned char* line, int maxLength)
{
    // vtable +0x24: remember where the line starts.
    int const start = GetPosition();

    // vtable +0x1c: RProtectedGameFile::Readn.
    int const count = Readn(line, maxLength - 1);

    // Scan for the newline, keeping it in the resulting length.
    int length = 0;
    while (length < count && line[length] != '\n')
        ++length;
    if (length < count)
        ++length;

    line[length] = '\0';

    // The implementation seeks back to the end of the line and returns its strlen;
    // both calls are folded into one here.
    auto const lineLength = std::strlen(reinterpret_cast<char const*>(line));
    Seek(start + static_cast<int>(lineLength));
    return static_cast<int>(lineLength);
}

// RProtectedGameFile::Readn(void*, int) @ 0x4ae5c0
int RProtectedGameFile::Readn(void* data, int length)
{
    unsigned char* out = static_cast<unsigned char*>(data);
    unsigned char* const begin = out;

    int const start = GetPosition();
    int remaining = length;

    // Never read past the end of the plaintext.
    int const fileLength = GetFileLength();
    if (start + remaining > fileLength)
        remaining = fileLength - start;
    if (remaining == 0)
        return static_cast<int>(out - begin);

    // Serve the part covered by the cached block, if any.
    if (blockOffset_ >= 0 && start >= blockOffset_
        && start < blockOffset_ + blockLength_) {
        int const offsetInBlock = start % kBlockSize;
        int count = blockLength_ - offsetInBlock;
        if (remaining < count)
            count = remaining;

        std::memcpy(out, block_.data() + offsetInBlock, static_cast<std::size_t>(count));
        // vtable +0x18: RGameFile::Seek(int).
        if (Seek(start + count) != 0) {
            blockOffset_ = -1;
            return -1;
        }

        out += count;
        remaining -= count;
        if (remaining == 0)
            return static_cast<int>(out - begin);
    }

    // Refill the cache block by block.
    do {
        // vtable +0x24: RProtectedGameFile::GetPosition.
        int const position = GetPosition();
        int const offsetInBlock = position % kBlockSize;
        int const blockStart = position - offsetInBlock;

        // Physical offset of the block inside the DRM container.
        int const drmOffset = static_cast<int>(DRMContentStartOffset(contentHandle_));
        if (Seek(blockStart + drmOffset) != 0)
            break;

        int const available = GetFileLength() - blockStart;
        int const readLength = available > kBlockSize ? kBlockSize : available;

        // Direct call to the base implementation (not virtual).
        int const count = RGameFile::Readn(block_.data(), readLength);
        if (count < 0)
            break;
        if (Seek(blockStart + count) != 0)
            break;

        blockOffset_ = blockStart;
        blockLength_ = count;

        // Decrypt the freshly read block in place.
        DRMDecryptContent(contentHandle_, block_.data(), block_.data(),
                          static_cast<unsigned int>(count));

        int chunk = count - offsetInBlock;
        if (remaining < chunk)
            chunk = remaining;

        std::memcpy(out, block_.data() + offsetInBlock, static_cast<std::size_t>(chunk));
        if (Seek(position + chunk) != 0)
            break;

        out += chunk;
        remaining -= chunk;
    } while (remaining != 0);

    // On success the loop drains `remaining`; any early exit is an error.
    if (remaining != 0) {
        blockOffset_ = -1;
        return -1;
    }
    return static_cast<int>(out - begin);
}

// RProtectedGameFile::Close() @ 0x4ae830
int RProtectedGameFile::Close()
{
    return RGameFile::Close();
}

// RProtectedGameFile::OpenRead(Tdes const&, CFileTrackSystem*) @ 0x4ae844
int RProtectedGameFile::OpenRead(Tdes const& name, CFileTrackSystem* trackSystem)
{
    blockOffset_ = -1; // invalidate the block cache
    return RGameFile::OpenRead(name, trackSystem);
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
