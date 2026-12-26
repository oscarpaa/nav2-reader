// CMapInfo.cpp - Nav2 mapinfo.dat header reader.
#include "nav2/CMapInfo.hpp"

#include <stdexcept>

namespace nav2 {

bool CMapInfo::Parse(TBytes const& data, TMapInfoHeader& out)
{
    if (data.size() < kHeaderSize)
        return false;
    if (data[0] != 'S' || data[1] != 'T' || data[2] != 'R'
        || data[3] != 'E' || data[4] != 'E' || data[5] != 'T') {
        return false;
    }

    TMapInfoHeader header;
    header.version = U16Le(data.data() + 0x06);
    header.format = U16Le(data.data() + 0x0a);
    header.build = U16Le(data.data() + 0x0c);
    header.minX = S32Le(data.data() + 0x0e);
    header.maxX = S32Le(data.data() + 0x12);
    header.minY = S32Le(data.data() + 0x16);
    header.maxY = S32Le(data.data() + 0x1a);
    header.flags = U32Le(data.data() + 0x1e);
    if (header.minX > header.maxX || header.minY > header.maxY)
        return false;
    out = header;
    return true;
}

TMapInfoHeader CMapInfo::FromFile(std::filesystem::path const& path)
{
    TMapInfoHeader header;
    if (!Parse(ReadFile(path), header))
        throw std::runtime_error("invalid mapinfo.dat: " + path.string());
    return header;
}

} // namespace nav2
