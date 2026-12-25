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

    file.version_ = file.header_.words[0];

    std::size_t const count = (data.size() - TFaceHeader::kSize) / 4;
    file.indexWords_.reserve(count);
    for (std::size_t offset = TFaceHeader::kSize; offset + 4 <= data.size(); offset += 4)
        file.indexWords_.push_back(U32Le(data.data() + offset));

    file.valid_ = true;
    return file;
}

CFaceFile CFaceFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
