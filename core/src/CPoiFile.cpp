// CPoiFile.cpp - reader for poi.dat.
#include "nav2/CPoiFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

bool CPoiFile::Parse(TBytes const& data, TPoiHeader& out)
{
    if (data.size() < 24)
        return false;
    if (!(data[0] == 'P' && data[1] == 'O' && data[2] == 'I' && data[3] == 'S'))
        return false;
    out.signature = U32Le(data.data() + 0x00);
    out.version = static_cast<std::uint16_t>(U16Le(data.data() + 0x04));
    out.field06 = static_cast<std::uint16_t>(U16Le(data.data() + 0x06));
    out.field08 = U32Le(data.data() + 0x08);
    out.field0c = U32Le(data.data() + 0x0c);
    out.field10 = U32Le(data.data() + 0x10);
    out.field14 = U32Le(data.data() + 0x14);
    // Legacy field kept for compatibility with existing consumers.
    out.recordsOffset = 0x12;
    return true;
}

CPoiFile CPoiFile::FromBuffer(TBytes const& data)
{
    CPoiFile file;
    if (!Parse(data, file.header_))
        return file;

    std::size_t const count = (data.size() - 24) / 4;
    file.table_.reserve(count);
    for (std::size_t offset = 24; offset + 4 <= data.size(); offset += 4)
        file.table_.push_back(U32Le(data.data() + offset));

    file.valid_ = true;
    return file;
}

CPoiFile CPoiFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
