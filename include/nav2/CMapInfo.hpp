// CMapInfo.hpp - Nav2 mapinfo.dat header reader.
#pragma once

#include <cstddef>
#include <cstdint>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed mapinfo.dat header (62 bytes in the shipped maps).
struct TMapInfoHeader {
    std::uint16_t version = 0;   ///< 0x06, e.g. 770 or 810
    std::uint16_t format = 0;    ///< 0x0a, 0x01fb
    std::uint16_t build = 0;     ///< 0x0c
    std::int32_t minX = 0;       ///< 0x0e
    std::int32_t maxX = 0;       ///< 0x12
    std::int32_t minY = 0;       ///< 0x16
    std::int32_t maxY = 0;       ///< 0x1a
    std::uint32_t flags = 0;     ///< 0x1e
};

class CMapInfo {
public:
    static constexpr std::size_t kHeaderSize = 0x20;

    static bool Parse(TBytes const& data, TMapInfoHeader& out);
    static TMapInfoHeader FromFile(std::filesystem::path const& path);
};

} // namespace nav2
