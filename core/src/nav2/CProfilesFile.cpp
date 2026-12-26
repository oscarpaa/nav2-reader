// CProfilesFile.cpp - reader for profiles.dat.
#include "nav2/CProfilesFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CProfilesFile CProfilesFile::FromBuffer(TBytes const& data)
{
    CProfilesFile file;
    if (data.size() < 8)
        return file;
    file.version_ = U32Le(data.data() + 0);
    for (std::size_t offset = 0; offset + 4 <= data.size() && file.values_.size() < 16; offset += 4)
        file.values_.push_back(U32Le(data.data() + offset));
    file.valid_ = true;
    return file;
}

CProfilesFile CProfilesFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
