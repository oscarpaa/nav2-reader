// CCrPoiFile.hpp - reader for crpoi.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a crpoi.dat file.
struct TCrPoiHeader {
    static constexpr std::size_t kMinSize = 24;

    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
};

/// Parses the header and section table of a crpoi.dat file.
class CCrPoiFile {
public:
    static CCrPoiFile FromBuffer(TBytes const& data);
    static CCrPoiFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TCrPoiHeader const& Header() const { return header_; }
    std::vector<std::uint32_t> const& SectionOffsets() const { return sectionOffsets_; }
    TBytes const& Data() const { return data_; }

private:
    bool valid_ = false;
    TCrPoiHeader header_;
    std::vector<std::uint32_t> sectionOffsets_;
    TBytes data_;
};

} // namespace nav2
