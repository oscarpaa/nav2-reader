// CPoiFile.cpp - Nav2 poi.dat header reader.
#include "nav2/CPoiFile.hpp"

#include <stdexcept>

namespace nav2 {

bool CPoiFile::Parse(TBytes const& data, TPoiHeader& out)
{
    if (data.size() < kHeaderSize)
        return false;
    if (data[0] != 'P' || data[1] != 'O' || data[2] != 'I' || data[3] != 'S')
        return false;

    TPoiHeader header;
    header.version = U16Le(data.data() + 4);
    header.format = U16Le(data.data() + 6);
    header.field08 = U32Le(data.data() + 8);
    header.field0c = U32Le(data.data() + 0xc);
    header.field10 = U16Le(data.data() + 0x10);
    header.recordsOffset = kHeaderSize;
    if (header.version == 0 || header.format == 0)
        return false;
    out = header;
    return true;
}

TPoiHeader CPoiFile::FromFile(std::filesystem::path const& path)
{
    TPoiHeader header;
    if (!Parse(ReadFile(path), header))
        throw std::runtime_error("invalid poi.dat: " + path.string());
    return header;
}

} // namespace nav2
