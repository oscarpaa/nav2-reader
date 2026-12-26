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
    if (header.totalSize < 0x20)
        return false;
    if (U32Le(data.data() + 4) != 0)
        return false;

    for (std::size_t i = 0; i < header.sectionOffsets.size(); ++i)
        header.sectionOffsets[i] = U32Le(data.data() + 8 + 4 * i);
    for (std::uint32_t offset : header.sectionOffsets) {
        if (offset < 0x18 || offset > data.size())
            return false;
    }
    std::sort(header.sectionOffsets.begin(), header.sectionOffsets.end());

    header.widthsCount = U16Le(data.data() + 0x18);
    const std::size_t widthsEnd = 0x1a + 4u * header.widthsCount;
    if (header.widthsCount > 0 && widthsEnd <= data.size() && widthsEnd <= header.sectionOffsets[0]) {
        for (std::uint16_t i = 0; i < header.widthsCount; ++i) {
            header.widths.push_back(U32Le(data.data() + 0x1a + 4 * i));
        }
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

CTablesFile::CTablesFile(TBytes data)
    : data_(std::move(data))
{
    valid_ = Parse(data_, header_);
}

std::size_t CTablesFile::SectionSize(std::size_t index) const
{
    if (!valid_ || index >= header_.sectionOffsets.size())
        return 0;
    const std::size_t begin = header_.sectionOffsets[index];
    const std::size_t end = (index + 1 < header_.sectionOffsets.size())
        ? header_.sectionOffsets[index + 1]
        : std::min<std::size_t>(header_.totalSize, data_.size());
    if (end < begin || end > data_.size())
        return 0;
    return end - begin;
}

TBytes CTablesFile::SectionData(std::size_t index) const
{
    if (!valid_ || index >= header_.sectionOffsets.size())
        return {};
    const std::size_t begin = header_.sectionOffsets[index];
    const std::size_t size = SectionSize(index);
    if (begin + size > data_.size())
        return {};
    return TBytes(data_.begin() + static_cast<std::ptrdiff_t>(begin),
                  data_.begin() + static_cast<std::ptrdiff_t>(begin + size));
}

} // namespace nav2
