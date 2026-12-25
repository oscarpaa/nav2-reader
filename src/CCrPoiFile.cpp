// CCrPoiFile.cpp - reader for crpoi.dat.
#include "nav2/CCrPoiFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CCrPoiFile CCrPoiFile::FromBuffer(TBytes const& data)
{
    CCrPoiFile file;
    if (data.size() < TCrPoiHeader::kMinSize)
        return file;

    file.header_.field00 = U32Le(data.data() + 0x00);
    file.header_.field04 = U32Le(data.data() + 0x04);
    file.header_.field08 = U32Le(data.data() + 0x08);
    file.header_.field0c = U32Le(data.data() + 0x0c);
    file.header_.field10 = U32Le(data.data() + 0x10);
    file.header_.field14 = U32Le(data.data() + 0x14);

    // Collect leading u32 values that look like in-file offsets.
    for (std::size_t offset = 0; offset + 4 <= data.size() && offset < 256; offset += 4) {
        std::uint32_t const value = U32Le(data.data() + offset);
        if (value > data.size())
            break;
        file.sectionOffsets_.push_back(value);
    }

    file.data_ = data;
    file.valid_ = true;
    return file;
}

CCrPoiFile CCrPoiFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
