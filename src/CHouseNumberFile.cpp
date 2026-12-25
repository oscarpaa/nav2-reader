// CHouseNumberFile.cpp - reader for housenrs.dat.
#include "nav2/CHouseNumberFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CHouseNumberFile CHouseNumberFile::FromBuffer(TBytes const& data)
{
    CHouseNumberFile file;
    if (data.size() < 32)
        return file;
    for (std::size_t i = 0; i < file.header_.values.size(); ++i)
        file.header_.values[i] = U32Le(data.data() + i * 4);
    file.data_ = data;
    file.valid_ = true;
    return file;
}

CHouseNumberFile CHouseNumberFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
