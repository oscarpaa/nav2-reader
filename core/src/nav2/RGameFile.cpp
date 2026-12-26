// RGameFile.cpp - basic file wrapper implementation.
#include "nav2/RProtectedGameFile.hpp"

#include <cstring>
#include <string>

#include "nav2/CSessionKey.hpp"

namespace nav2 {

RGameFile::RGameFile() = default;

RGameFile::~RGameFile()
{
    Close();
}

int RGameFile::OpenRead(Tdes const& name, CFileTrackSystem*)
{
    Close();
    std::string const path(reinterpret_cast<char const*>(name.Ptr()), name.Length());
    file_ = std::fopen(path.c_str(), "rb");
    return file_ != nullptr ? 0 : -1;
}

int RGameFile::OpenWrite(Tdes const&, CFileTrackSystem*, int)
{
    return -1;
}

int RGameFile::Close()
{
    if (file_ != nullptr) {
        std::fclose(file_);
        file_ = nullptr;
    }
    return 0;
}

int RGameFile::Seek(int position)
{
    if (file_ == nullptr)
        return -1;
    return std::fseek(file_, position, SEEK_SET) == 0 ? 0 : -1;
}

int RGameFile::Readn(void* data, int length)
{
    if (file_ == nullptr || length < 0)
        return -1;
    std::size_t const count =
        std::fread(data, 1, static_cast<std::size_t>(length), file_);
    return static_cast<int>(count);
}

int RGameFile::ReadLine(unsigned char* line, int maxLength)
{
    if (file_ == nullptr || line == nullptr || maxLength <= 0)
        return -1;
    if (std::fgets(reinterpret_cast<char*>(line), maxLength, file_) == nullptr) {
        line[0] = 0;
        return 0;
    }
    return static_cast<int>(std::strlen(reinterpret_cast<char const*>(line)));
}

int RGameFile::GetPosition()
{
    if (file_ == nullptr)
        return -1;
    long const position = std::ftell(file_);
    return position < 0 ? -1 : static_cast<int>(position);
}

int RGameFile::GetFileLength()
{
    if (file_ == nullptr)
        return -1;
    long const current = std::ftell(file_);
    if (current < 0)
        return -1;
    if (std::fseek(file_, 0, SEEK_END) != 0)
        return -1;
    long const end = std::ftell(file_);
    std::fseek(file_, current, SEEK_SET);
    return end < 0 ? -1 : static_cast<int>(end);
}

int RGameFile::Write(unsigned char const*, int)
{
    return -1;
}

int RGameFile::WriteLine(unsigned char const*)
{
    return -1;
}

int RGameFile::Flush()
{
    if (file_ == nullptr)
        return -1;
    return std::fflush(file_) == 0 ? 0 : -1;
}

} // namespace nav2
