// CCrPoiFile.hpp - reader for crpoi.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a crpoi.dat file.
class CCrPoiFile {
public:
    static CCrPoiFile FromBuffer(TBytes const& data);
    static CCrPoiFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<std::uint32_t> const& Offsets() const { return offsets_; }

private:
    bool valid_ = false;
    std::vector<std::uint32_t> offsets_;
};

} // namespace nav2
