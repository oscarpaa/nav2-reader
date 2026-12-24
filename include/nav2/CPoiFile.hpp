// CPoiFile.hpp - Nav2 poi.dat header reader.
#pragma once

#include <cstddef>
#include <cstdint>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of poi.dat: "POIS" magic followed by version/flags/counters and the
/// start of the bit-packed POI record stream.
struct TPoiHeader {
    std::uint16_t version = 0;
    std::uint16_t format = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint16_t field10 = 0;
    std::size_t recordsOffset = 0;
};

class CPoiFile {
public:
    static constexpr std::size_t kHeaderSize = 0x12;

    static bool Parse(TBytes const& data, TPoiHeader& out);
    static TPoiHeader FromFile(std::filesystem::path const& path);
};

} // namespace nav2
