// CHouseNumberFile.hpp - reader for housenrs.dat.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a housenrs.dat file.
struct THouseNumberHeader {
    static constexpr std::size_t kSize = 32;
    static constexpr std::size_t kWordCount = kSize / 4;

    std::array<std::uint32_t, kWordCount> words{};
};

/// Provides access to the contents of housenrs.dat.
class CHouseNumberFile {
public:
    static CHouseNumberFile FromBuffer(TBytes const& data);
    static CHouseNumberFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    THouseNumberHeader const& Header() const { return header_; }
    TBytes const& Payload() const { return payload_; }
    TBytes const& Data() const { return data_; }

private:
    bool valid_ = false;
    THouseNumberHeader header_;
    TBytes payload_;
    TBytes data_;
};

} // namespace nav2
