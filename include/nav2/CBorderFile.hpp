// CBorderFile.hpp - reader for borders.dat block table.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// Size-prefixed block from a borders.dat file.
struct TBorderBlock {
    std::uint32_t declaredSize = 0;
    TBytes data;
};

/// Parses the size-prefixed block table at the start of borders.dat.
class CBorderFile {
public:
    static CBorderFile FromBuffer(TBytes const& data);
    static CBorderFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    std::vector<TBorderBlock> const& Blocks() const { return blocks_; }

private:
    bool valid_ = false;
    std::vector<TBorderBlock> blocks_;
};

} // namespace nav2
