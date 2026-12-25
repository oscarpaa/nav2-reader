// CFaceFile.hpp - reader for faces.dat.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header record stored at the start of a faces.dat file.
struct TFaceHeader {
    static constexpr std::size_t kSize = 0x74;
    static constexpr std::size_t kWordCount = kSize / 4;

    std::array<std::uint32_t, kWordCount> words{};
};

/// Parses the header and payload layout of a faces.dat file.
class CFaceFile {
public:
    static CFaceFile FromBuffer(TBytes const& data);
    static CFaceFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TFaceHeader const& Header() const { return header_; }
    TBytes const& Payload() const { return payload_; }
    std::uint32_t DeclaredDataSize() const { return declaredDataSize_; }

private:
    bool valid_ = false;
    std::uint32_t declaredDataSize_ = 0;
    TFaceHeader header_;
    TBytes payload_;
};

} // namespace nav2
