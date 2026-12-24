// CTimeZoneTable.hpp - Nav2 timezone/country table stored in the .meta.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// One entry of the timezone table at the beginning of the decrypted .meta.
struct TTimeZoneEntry {
    std::string countryCode; ///< 3-letter ISO country code (e.g. "ESP")
    std::uint16_t zoneCode = 0; ///< two bytes after the country code
    std::string timeZone;    ///< NUL-terminated IANA name (e.g. "Europe/Madrid")
};

class CTimeZoneTable {
public:
    /// Parses the table starting at `offset` (0x5c in the shipped .meta files).
    /// `consumed` receives the number of bytes read when not null.
    static bool Parse(TBytes const& meta, std::size_t offset,
                      std::vector<TTimeZoneEntry>& out,
                      std::size_t* consumed = nullptr);
};

} // namespace nav2
