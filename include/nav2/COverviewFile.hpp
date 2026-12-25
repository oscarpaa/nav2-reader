// COverviewFile.hpp - reader for overview.dat.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of an overview.dat file.
class COverviewFile {
public:
    static COverviewFile FromBuffer(TBytes const& data);
    static COverviewFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<std::uint32_t> const& HeaderWords() const { return headerWords_; }

private:
    bool valid_ = false;
    std::vector<std::uint32_t> headerWords_;
};

} // namespace nav2
