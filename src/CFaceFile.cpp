// CFaceFile.cpp - reader for faces.dat header.
#include "nav2/CFaceFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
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
    file.valid_ = true;
    return file;
}

CFaceFile CFaceFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
