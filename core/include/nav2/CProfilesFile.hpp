// CProfilesFile.hpp - reader for profiles.dat.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a profiles.dat file.
class CProfilesFile {
public:
    static CProfilesFile FromBuffer(TBytes const& data);
    static CProfilesFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::uint32_t Version() const { return version_; }
    std::vector<std::uint32_t> const& Values() const { return values_; }

private:
    bool valid_ = false;
    std::uint32_t version_ = 0;
    std::vector<std::uint32_t> values_;
};

} // namespace nav2
