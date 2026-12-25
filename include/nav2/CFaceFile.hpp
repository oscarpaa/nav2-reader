// CFaceFile.hpp - reader for faces.dat header.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a faces.dat file.
struct TFaceHeader {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t field18 = 0;
    std::uint32_t field1c = 0;
};

/// Parses the fixed header at the start of faces.dat.
class CFaceFile {
public:
    static CFaceFile FromBuffer(TBytes const& data);
    static CFaceFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TFaceHeader const& Header() const { return header_; }

private:
    bool valid_ = false;
    TFaceHeader header_;
};

} // namespace nav2
