// CTablesFile.cpp - Nav2 tables.dat header reader.
#include "nav2/CTablesFile.hpp"

#include <algorithm>
#include <stdexcept>

namespace nav2 {

bool CTablesFile::Parse(TBytes const& data, TTablesHeader& out)
{
    if (data.size() < 0x20)
        return false;

    TTablesHeader header;
    header.totalSize = U32Le(data.data());
    if (header.totalSize < 0x20 || header.totalSize > data.size() + 0x10000)
        return false;
    if (U32Le(data.data() + 4) != 0)
        return false;

    for (std::size_t i = 0; i < header.sectionOffsets.size(); ++i)
        header.sectionOffsets[i] = U32Le(data.data() + 8 + 4 * i);
    for (std::uint32_t offset : header.sectionOffsets) {
        if (offset < 0x18 || offset > header.totalSize)
            return false;
    }
    std::sort(header.sectionOffsets.begin(), header.sectionOffsets.end());

    header.widthsCount = U16Le(data.data() + 0x18);
    if (header.widthsCount == 0 || 0x1a + 4u * header.widthsCount > header.sectionOffsets[0])
        return false;
    for (std::uint16_t i = 0; i < header.widthsCount; ++i) {
        std::uint32_t const value = U32Le(data.data() + 0x1a + 4 * i);
        if (value > 64)
            return false;
        header.widths.push_back(value);
    }

    out = std::move(header);
    return true;
}

TTablesHeader CTablesFile::FromFile(std::filesystem::path const& path)
{
    TTablesHeader header;
    if (!Parse(ReadFile(path), header))
        throw std::runtime_error("invalid tables.dat: " + path.string());
    return header;
}

} // namespace nav2
