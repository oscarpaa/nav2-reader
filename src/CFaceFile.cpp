// CFaceFile.cpp - reader for faces.dat.
#include "nav2/CFaceFile.hpp"

#include "nav2/CHuffman.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

namespace {

bool TryReadTreeHeader(TBytes const& data, std::size_t offset,
                       THuffmanHeader& header)
{
    if (offset + 9 > data.size())
        return false;
    try {
        header = ReadHuffmanHeader(data.data() + offset, data.size() - offset);
    } catch (std::runtime_error const&) {
        return false;
    }
    if (header.blobSize == 0 || header.symbolBase > 0x100000
        || header.leafBits == 0 || header.leafBits > 16)
        return false;
    if (offset + 9 + header.blobSize > data.size())
        return false;
    return true;
}

} // namespace

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
    if (data.size() < TFaceHeader::kSize)
        return file;

    for (std::size_t i = 0; i < TFaceHeader::kWordCount; ++i)
        file.header_.words[i] = U32Le(data.data() + i * 4);

    file.declaredDataSize_ = file.header_.words[0x68 / 4];
    std::size_t offset = TFaceHeader::kSize;
    file.postTreeOffset_ = offset;
    file.payload_.assign(data.begin() + static_cast<std::ptrdiff_t>(offset),
                         data.end());

    // Parse embedded Huffman trees at the start of the payload when present.
    std::size_t j = offset;
    std::vector<TFaceTree> found;
    for (std::size_t t = 0; t < 16; ++t) {
        THuffmanHeader h;
        if (!TryReadTreeHeader(data, j, h))
            break;
        TFaceTree entry;
        entry.offset = j;
        entry.tree = CHuffmanTree::FromBlob(h.blob, h.symbolBase, h.leafBits);
        found.push_back(std::move(entry));
        j += 9 + h.blobSize;
    }
    if (found.size() >= 2) {
        file.trees_ = std::move(found);
        file.postTreeOffset_ = j;
        file.payload_.assign(data.begin() + static_cast<std::ptrdiff_t>(file.postTreeOffset_),
                             data.end());
    }

    file.valid_ = true;
    return file;
}

CFaceFile CFaceFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
