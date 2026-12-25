// CMetFile.hpp - reader for .met map metadata files.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a .met metadata file.
class CMetFile {
public:
    static CMetFile FromBuffer(TBytes const& data);
    static CMetFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::uint32_t HeaderValue() const { return headerValue_; }
    std::vector<std::string> const& Strings() const { return strings_; }

private:
    bool valid_ = false;
    std::uint32_t headerValue_ = 0;
    std::vector<std::string> strings_;
};

} // namespace nav2
