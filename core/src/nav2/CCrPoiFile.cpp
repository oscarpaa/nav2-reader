// CCrPoiFile.cpp - reader for crpoi.dat.
#include "nav2/CCrPoiFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CCrPoiFile CCrPoiFile::FromBuffer(TBytes const& data)
{
    CCrPoiFile file;
    if (data.size() < 16)
        return file;

    // Leading u32 values form an offset table while they are in-file offsets.
    std::uint32_t previous = 0;
    for (std::size_t offset = 0; offset + 4 <= data.size() && file.offsets_.size() < 256; offset += 4) {
        std::uint32_t const value = U32Le(data.data() + offset);
        if (value > data.size())
            break;
        if (!file.offsets_.empty() && value < previous)
            break;
        file.offsets_.push_back(value);
        previous = value;
        if (file.offsets_.size() >= 2 && value == 0)
            break;
    }

    file.valid_ = !file.offsets_.empty();
    return file;
}

CCrPoiFile CCrPoiFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
