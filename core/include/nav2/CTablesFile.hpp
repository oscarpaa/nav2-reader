// CTablesFile.hpp - Nav2 tables.dat header reader.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of tables.dat: total declared size, four section offsets and a run
/// of small integers (field widths / entry counts) before the bit-packed data.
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
};

} // namespace nav2
