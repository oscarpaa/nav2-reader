// TMapInfo.hpp - parsed header of mapinfo.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

inline constexpr char kMapInfoMagic[] = "STREET";
inline constexpr std::uint32_t kMapInfoVersionMin = 200;
inline constexpr std::uint32_t kMapInfoVersionMax = 810;
inline constexpr std::uint32_t kMapInfoNewFormatVersion = 700;
inline constexpr std::uint32_t kMapInfoFlagsVersion = 500;
inline constexpr std::uint32_t kMapInfoExtendedFlags = 0x00800000;
inline constexpr std::size_t kMapInfoHeaderSize = 14;
inline constexpr std::size_t kMapInfoFieldBlockSize = 0x74;

struct TMapInfoCounter {
    std::size_t offset = 0;
    std::string field;
    std::uint32_t value = 0;
};

struct TMapInfoCounterGroup {
    std::string name;
    std::vector<TMapInfoCounter> entries;
};

/// Parsed header of mapinfo.dat.
///
/// Field positions follow CData::ReadMapInfo in NavCore 9.884. The counter
/// groups are the int32 values read after the 116-byte field block; their
/// meaning is still unknown, so they are exposed raw with the CData field
/// offsets documented in analysis/NAV2_MAP_FORMAT.md.
struct TMapInfo {
    std::string magic;
    std::uint32_t version = 0;
    std::uint32_t flags = 0;
    bool newFormat = false;
    std::uint8_t product = 0;
    TBytes fieldBlock;
    std::size_t fieldBlockOffset = 0;
    std::uint32_t seekDelta = 0;
    std::size_t countersOffset = 0;
    std::vector<TMapInfoCounterGroup> counters;
    /// True when mapinfo.dat ends after the header: for version >= 700 the
    /// rest of the map info can live in the protected .meta file.
    bool truncated = false;
};

/// Parse mapinfo.dat. Throws std::runtime_error on malformed input.
TMapInfo ParseMapInfo(TBytes const& data);

} // namespace nav2
