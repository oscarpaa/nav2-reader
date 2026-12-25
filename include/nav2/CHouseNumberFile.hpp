// CHouseNumberFile.hpp - reader for housenrs.dat.
#pragma once

#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a housenrs.dat file.
struct THouseNumberHeader {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t field18 = 0;
    std::uint32_t field1c = 0;
};

/// Provides access to the contents of housenrs.dat.
class CHouseNumberFile {
public:
    static CHouseNumberFile FromBuffer(TBytes const& data);
    static CHouseNumberFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    THouseNumberHeader const& Header() const { return header_; }
    TBytes const& Data() const { return data_; }

private:
    bool valid_ = false;
    THouseNumberHeader header_;
    TBytes data_;
};

} // namespace nav2
