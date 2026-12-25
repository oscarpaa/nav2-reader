// CPhonemeFile.hpp - reader for cphoneme.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Parsed contents of a cphoneme.dat file.
class CPhonemeFile {
public:
    static constexpr std::size_t kMagicSize = 12;

    static CPhonemeFile FromBuffer(TBytes const& data);
    static CPhonemeFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::uint32_t SectionOffset() const { return sectionOffset_; }
    std::uint32_t RecordCount() const { return recordCount_; }
    std::vector<std::uint32_t> const& Table() const { return table_; }

private:
    bool valid_ = false;
    std::uint32_t sectionOffset_ = 0;
    std::uint32_t recordCount_ = 0;
    std::vector<std::uint32_t> table_;
};

} // namespace nav2
