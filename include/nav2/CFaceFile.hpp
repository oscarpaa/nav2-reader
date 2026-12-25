// CFaceFile.hpp - reader for faces.dat.
#pragma once

#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header record stored at the start of a faces.dat file.
struct TFaceHeader {
    static constexpr std::size_t kSize = 0x74;

    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t field18 = 0;
    std::uint32_t field1c = 0;
    std::uint32_t field20 = 0;
    std::uint32_t field24 = 0;
    std::uint32_t field28 = 0;
    std::uint32_t field2c = 0;
    std::uint32_t field30 = 0;
    std::uint32_t field34 = 0;
    std::uint32_t field38 = 0;
    std::uint32_t field3c = 0;
    std::uint32_t field40 = 0;
    std::uint32_t field44 = 0;
    std::uint32_t field48 = 0;
    std::uint32_t field4c = 0;
    std::uint32_t field50 = 0;
    std::uint32_t field54 = 0;
    std::uint32_t field58 = 0;
    std::uint32_t field5c = 0;
    std::uint32_t field60 = 0;
    std::uint32_t field64 = 0;
    std::uint32_t field68 = 0;
    std::uint32_t field6c = 0;
    std::uint32_t field70 = 0;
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
