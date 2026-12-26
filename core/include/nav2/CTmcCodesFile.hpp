// CTmcCodesFile.hpp - reader for tmccodes.dat.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a tmccodes.dat file.
struct TTmcCodesHeader {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
};

/// Parses the header of a tmccodes.dat file.
class CTmcCodesFile {
public:
    static CTmcCodesFile FromBuffer(TBytes const& data);
    static CTmcCodesFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TTmcCodesHeader const& Header() const { return header_; }
    std::vector<std::uint32_t> const& Table() const { return table_; }

private:
    bool valid_ = false;
    TTmcCodesHeader header_;
    std::vector<std::uint32_t> table_;
};

} // namespace nav2
