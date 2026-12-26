// CTablesFile.hpp - Nav2 tables.dat header reader.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of tables.dat: total declared size and four section offsets.
struct TTablesHeader {
    std::uint32_t totalSize = 0;
    std::array<std::uint32_t, 4> sectionOffsets{};
    std::uint16_t widthsCount = 0;
    std::vector<std::uint32_t> widths;
};

class CTablesFile {
public:
    static bool Parse(TBytes const& data, TTablesHeader& out);
    static TTablesHeader FromFile(std::filesystem::path const& path);

    explicit CTablesFile(TBytes data);

    bool Valid() const { return valid_; }
    TTablesHeader const& Header() const { return header_; }
    TBytes const& Data() const { return data_; }

    std::size_t SectionSize(std::size_t index) const;
    TBytes SectionData(std::size_t index) const;

private:
    TBytes data_;
    TTablesHeader header_;
    bool valid_ = false;
};

} // namespace nav2
