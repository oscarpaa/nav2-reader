// COverviewFile.cpp - reader for overview.dat.
#include "nav2/COverviewFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

COverviewFile COverviewFile::FromBuffer(TBytes const& data)
{
    COverviewFile file;
    if (data.size() < 16)
        return file;
    for (std::size_t i = 0; i < 16 && i * 4 + 4 <= data.size(); ++i)
        file.headerWords_.push_back(U32Le(data.data() + i * 4));
    file.valid_ = true;
    return file;
}

COverviewFile COverviewFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
