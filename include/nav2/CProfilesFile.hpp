// CProfilesFile.hpp - reader for profiles.dat.
#pragma once

#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a profiles.dat file.
struct TProfilesHeader {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
};

/// Parses the header of a profiles.dat file.
class CProfilesFile {
public:
    static CProfilesFile FromBuffer(TBytes const& data);
    static CProfilesFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TProfilesHeader const& Header() const { return header_; }
    TBytes const& Data() const { return data_; }

private:
    bool valid_ = false;
    TProfilesHeader header_;
    TBytes data_;
};

} // namespace nav2
