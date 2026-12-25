// CProfilesFile.cpp - reader for profiles.dat.
#include "nav2/CProfilesFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CProfilesFile CProfilesFile::FromBuffer(TBytes const& data)
{
    CProfilesFile file;
    if (data.size() < 24)
        return file;
    file.header_.field00 = U32Le(data.data() + 0x00);
    file.header_.field04 = U32Le(data.data() + 0x04);
    file.header_.field08 = U32Le(data.data() + 0x08);
    file.header_.field0c = U32Le(data.data() + 0x0c);
    file.header_.field10 = U32Le(data.data() + 0x10);
    file.header_.field14 = U32Le(data.data() + 0x14);
    file.data_ = data;
    file.valid_ = true;
    return file;
}

CProfilesFile CProfilesFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
