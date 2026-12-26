// CTrafficFile.hpp - reader for traffic.dat.
#pragma once

#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a traffic.dat file.
class CTrafficFile {
public:
    static CTrafficFile FromBuffer(TBytes const& data);
    static CTrafficFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<std::string> const& Lines() const { return lines_; }

private:
    bool valid_ = false;
    std::vector<std::string> lines_;
};

} // namespace nav2
