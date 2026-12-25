// CFaceFile.hpp - reader for faces.dat.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header record stored at the start of a faces.dat file.
struct TFaceHeader {
    static constexpr std::size_t kSize = 0x74;
    static constexpr std::size_t kWordCount = kSize / 4;

    std::array<std::uint32_t, kWordCount> words{};
};

/// Parsed contents of a faces.dat file.
class CFaceFile {
public:
    static CFaceFile FromBuffer(TBytes const& data);
    static CFaceFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TFaceHeader const& Header() const { return header_; }
    std::vector<std::uint32_t> const& PostHeaderWords() const { return postHeaderWords_; }

private:
    bool valid_ = false;
    TFaceHeader header_;
    std::vector<std::uint32_t> postHeaderWords_;
};

} // namespace nav2
