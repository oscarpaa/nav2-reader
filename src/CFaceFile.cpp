// CFaceFile.cpp - reader for faces.dat.
#include "nav2/CFaceFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
    if (data.size() < TFaceHeader::kSize)
        return file;

    std::size_t const o = 0;
    file.header_.field00 = U32Le(data.data() + o + 0x00);
    file.header_.field04 = U32Le(data.data() + o + 0x04);
    file.header_.field08 = U32Le(data.data() + o + 0x08);
    file.header_.field0c = U32Le(data.data() + o + 0x0c);
    file.header_.field10 = U32Le(data.data() + o + 0x10);
    file.header_.field14 = U32Le(data.data() + o + 0x14);
    file.header_.field18 = U32Le(data.data() + o + 0x18);
    file.header_.field1c = U32Le(data.data() + o + 0x1c);
    file.header_.field20 = U32Le(data.data() + o + 0x20);
    file.header_.field24 = U32Le(data.data() + o + 0x24);
    file.header_.field28 = U32Le(data.data() + o + 0x28);
    file.header_.field2c = U32Le(data.data() + o + 0x2c);
    file.header_.field30 = U32Le(data.data() + o + 0x30);
    file.header_.field34 = U32Le(data.data() + o + 0x34);
    file.header_.field38 = U32Le(data.data() + o + 0x38);
    file.header_.field3c = U32Le(data.data() + o + 0x3c);
    file.header_.field40 = U32Le(data.data() + o + 0x40);
    file.header_.field44 = U32Le(data.data() + o + 0x44);
    file.header_.field48 = U32Le(data.data() + o + 0x48);
    file.header_.field4c = U32Le(data.data() + o + 0x4c);
    file.header_.field50 = U32Le(data.data() + o + 0x50);
    file.header_.field54 = U32Le(data.data() + o + 0x54);
    file.header_.field58 = U32Le(data.data() + o + 0x58);
    file.header_.field5c = U32Le(data.data() + o + 0x5c);
    file.header_.field60 = U32Le(data.data() + o + 0x60);
    file.header_.field64 = U32Le(data.data() + o + 0x64);
    file.header_.field68 = U32Le(data.data() + o + 0x68);
    file.header_.field6c = U32Le(data.data() + o + 0x6c);
    file.header_.field70 = U32Le(data.data() + o + 0x70);

    file.declaredDataSize_ = file.header_.field68;
    file.payload_.assign(data.begin() + static_cast<std::ptrdiff_t>(TFaceHeader::kSize),
                         data.end());
    file.valid_ = true;
    return file;
}

CFaceFile CFaceFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
