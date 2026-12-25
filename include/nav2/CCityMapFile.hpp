// CCityMapFile.hpp - reader for citymap.dat.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a citymap.dat file.
class CCityMapFile {
public:
    static CCityMapFile FromBuffer(TBytes const& data);
    static CCityMapFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<std::uint32_t> const& HeaderWords() const { return headerWords_; }
    std::size_t RecordCount() const { return recordCount_; }

private:
    bool valid_ = false;
    std::size_t recordCount_ = 0;
    std::vector<std::uint32_t> headerWords_;
};

} // namespace nav2
