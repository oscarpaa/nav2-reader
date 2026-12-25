// CHouseNumberFile.cpp - reader for housenrs.dat.
#include "nav2/CHouseNumberFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CHouseNumberFile CHouseNumberFile::FromBuffer(TBytes const& data)
{
    CHouseNumberFile file;
    if (data.size() < THouseNumberHeader::kSize)
        return file;

    for (std::size_t i = 0; i < THouseNumberHeader::kWordCount; ++i)
        file.header_.words[i] = U32Le(data.data() + i * 4);

    file.payload_.assign(data.begin() + static_cast<std::ptrdiff_t>(THouseNumberHeader::kSize),
                         data.end());
    file.data_ = data;
    file.valid_ = true;
    return file;
}

CHouseNumberFile CHouseNumberFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
