// CPoiFile.hpp - reader for poi.dat.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed header of a poi.dat file.
struct TPoiHeader {
    std::uint32_t signature = 0;
    std::uint16_t version = 0;
    std::uint16_t field06 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t recordsOffset = 0;
};

/// Parsed contents of a poi.dat file.
class CPoiFile {
public:
    static bool Parse(TBytes const& data, TPoiHeader& out);
    static CPoiFile FromBuffer(TBytes const& data);
    static CPoiFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TPoiHeader const& Header() const { return header_; }
    std::vector<std::uint32_t> const& Table() const { return table_; }

private:
    bool valid_ = false;
    TPoiHeader header_;
    std::vector<std::uint32_t> table_;
};

} // namespace nav2
