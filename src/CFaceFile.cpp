// CFaceFile.cpp - reader for faces.dat.
#include "nav2/CFaceFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
    if (data.size() < TFaceHeader::kSize)
        return file;

    for (std::size_t i = 0; i < TFaceHeader::kWordCount; ++i)
        file.header_.words[i] = U32Le(data.data() + i * 4);

    file.declaredDataSize_ = file.header_.words[0x68 / 4];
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
