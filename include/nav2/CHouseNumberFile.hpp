// CHouseNumberFile.hpp - reader for housenrs.dat.
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a housenrs.dat file.
struct THouseNumberHeader {
    std::array<std::uint32_t, 8> values{};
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
