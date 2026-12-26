// CCityMapFile.cpp - reader for citymap.dat.
#include "nav2/CCityMapFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CCityMapFile CCityMapFile::FromBuffer(TBytes const& data)
{
    CCityMapFile file;
    if (data.size() < 16)
        return file;
    for (std::size_t i = 0; i < 16 && i * 4 + 4 <= data.size(); ++i)
        file.headerWords_.push_back(U32Le(data.data() + i * 4));
    file.recordCount_ = (data.size() > 16) ? (data.size() - 16) / 4 : 0;
    file.valid_ = true;
    return file;
}

CCityMapFile CCityMapFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
