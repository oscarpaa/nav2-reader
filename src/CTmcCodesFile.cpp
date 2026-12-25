// CTmcCodesFile.cpp - reader for tmccodes.dat.
#include "nav2/CTmcCodesFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CTmcCodesFile CTmcCodesFile::FromBuffer(TBytes const& data)
{
    CTmcCodesFile file;
    if (data.size() < 24)
        return file;

    file.header_.field00 = U32Le(data.data() + 0x00);
    file.header_.field04 = U32Le(data.data() + 0x04);
    file.header_.field08 = U32Le(data.data() + 0x08);
    file.header_.field0c = U32Le(data.data() + 0x0c);
    file.header_.field10 = U32Le(data.data() + 0x10);
    file.header_.field14 = U32Le(data.data() + 0x14);

    std::size_t const count = std::min<std::size_t>(data.size() / 4, 65536);
    file.table_.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
        file.table_.push_back(U32Le(data.data() + i * 4));

    file.valid_ = true;
    return file;
}

CTmcCodesFile CTmcCodesFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
