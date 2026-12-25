// CBorderFile.hpp - reader for borders.dat.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// One 12-byte record from a borders.dat block.
struct TBorderRecord {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
};

/// A parsed size-prefixed block from a borders.dat file.
struct TBorderBlock {
    std::uint32_t declaredSize = 0;
    std::vector<TBorderRecord> records;
    TBytes raw;
};

/// Parses the block table and records of a borders.dat file.
class CBorderFile {
public:
    static CBorderFile FromBuffer(TBytes const& data);
    static CBorderFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<TBorderBlock> const& Blocks() const { return blocks_; }
    TBytes const& TrailingData() const { return trailingData_; }

private:
    bool valid_ = false;
    std::vector<TBorderBlock> blocks_;
    TBytes trailingData_;
};

} // namespace nav2
