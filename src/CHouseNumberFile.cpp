// CHouseNumberFile.cpp - reader for housenrs.dat.
#include "nav2/CHouseNumberFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CHouseNumberFile CHouseNumberFile::FromBuffer(TBytes const& data)
{
    CHouseNumberFile file;
    if (data.size() < 32)
        return file;
    file.header_.field00 = U32Le(data.data() + 0x00);
    file.header_.field04 = U32Le(data.data() + 0x04);
    file.header_.field08 = U32Le(data.data() + 0x08);
    file.header_.field0c = U32Le(data.data() + 0x0c);
    file.header_.field10 = U32Le(data.data() + 0x10);
    file.header_.field14 = U32Le(data.data() + 0x14);
    file.header_.field18 = U32Le(data.data() + 0x18);
    file.header_.field1c = U32Le(data.data() + 0x1c);
    file.data_ = data;
    file.valid_ = true;
    return file;
}

CHouseNumberFile CHouseNumberFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
