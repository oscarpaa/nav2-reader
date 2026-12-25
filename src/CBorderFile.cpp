// CBorderFile.cpp - reader for borders.dat block table.
#include "nav2/CBorderFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CBorderFile CBorderFile::FromBuffer(TBytes const& data)
{
    CBorderFile file;
    std::size_t offset = 0;
    while (offset + 4 <= data.size()) {
        std::uint32_t const size = U32Le(data.data() + offset);
        offset += 4;
        if (size == 0 || offset + size > data.size())
            break;
        TBorderBlock block;
        block.declaredSize = size;
        block.data.assign(data.begin() + static_cast<std::ptrdiff_t>(offset),
                          data.begin() + static_cast<std::ptrdiff_t>(offset + size));
        file.blocks_.push_back(std::move(block));
        offset += size;
    }
    file.valid_ = !file.blocks_.empty();
    return file;
}

CBorderFile CBorderFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
