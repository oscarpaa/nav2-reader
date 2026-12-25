// CPhonemeFile.hpp - reader for cphoneme.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a cphoneme.dat file.
struct TPhonemeHeader {
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t field18 = 0;
    std::uint32_t field1c = 0;
};

/// Parses the header of a cphoneme.dat file.
class CPhonemeFile {
public:
    static constexpr std::size_t kMagicSize = 12;

    static CPhonemeFile FromBuffer(TBytes const& data);
    static CPhonemeFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    TPhonemeHeader const& Header() const { return header_; }
    TBytes const& Data() const { return data_; }

private:
    bool valid_ = false;
    TPhonemeHeader header_;
    TBytes data_;
};

} // namespace nav2
