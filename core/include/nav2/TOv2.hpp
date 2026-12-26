// TOv2.hpp - TomTom OV2 POI/camera records.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// One record of a TomTom OV2 POI/camera file.
struct TOv2Record {
    std::uint8_t type = 0;
    std::int32_t lonRaw = 0;
    std::int32_t latRaw = 0;
    std::string name;
    std::vector<std::uint8_t> extra;

    double Longitude() const { return lonRaw / 100000.0; }
    double Latitude() const { return latRaw / 100000.0; }
};

struct TOv2File {
    std::vector<TOv2Record> records;
    std::size_t deleted = 0;
    std::size_t unknown = 0;
    std::vector<std::string> warnings;
};

/// Parse the standard OV2 record stream (types 0, 1 and 2).
///
/// Type 3 (extended) records are recognised but their payload is not decoded
/// yet: the record is kept with its name and a warning is appended.
TOv2File ParseOv2(TBytes const& data);

} // namespace nav2
