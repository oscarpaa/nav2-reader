// CFaceFile.cpp - reader for faces.dat.
#include "nav2/CFaceFile.hpp"

#include <stdexcept>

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

TFaceMetInfo CFaceFile::ParseMet(TBytes const& data)
{
    TFaceMetInfo info;
    if (data.size() < 0x10)
        return info;
    info.version = U32Le(data.data());
    info.flag = data[4];
    std::size_t pos = 5;
    while (pos < data.size() && data[pos] != 0) {
        unsigned char const c = data[pos];
        if (c >= 32 && c < 127)
            info.sourceName.push_back(static_cast<char>(c));
        else
            break;
        ++pos;
    }
    // Skip null terminator.
    if (pos < data.size() && data[pos] == 0)
        ++pos;
    if (pos + 8 > data.size())
        return info;
    info.field08 = static_cast<std::uint64_t>(U32Le(data.data() + pos))
        | (static_cast<std::uint64_t>(U32Le(data.data() + pos + 4)) << 32);
    pos += 8;
    if (pos + 12 > data.size())
        return info;
    info.field10 = U32Le(data.data() + pos);
    info.field14 = U32Le(data.data() + pos + 4);
    info.field18 = U32Le(data.data() + pos + 8);
    pos += 12;

    // Read the Huffman tree chain.
    std::size_t treePos = pos;
    // Some files may have alignment/padding; fall back to scan if needed.
    bool canRead = true;
    for (int t = 0; t < 3; ++t) {
        THuffmanHeader h;
        if (!TryReadTreeHeader(data, treePos, h)) { canRead = false; break; }
        treePos += 9 + h.blobSize;
    }
    if (!canRead) {
        bool found = false;
        for (std::size_t i = pos; i + 9 <= data.size(); ++i) {
            std::size_t j = i;
            bool ok = true;
            for (int t = 0; t < 3; ++t) {
                THuffmanHeader h;
                if (!TryReadTreeHeader(data, j, h)) { ok = false; break; }
                j += 9 + h.blobSize;
            }
            if (ok) { treePos = i; found = true; break; }
        }
        if (!found)
            return info;
    } else {
        treePos = pos;
    }

    for (int t = 0; t < 3 && treePos + 9 <= data.size(); ++t) {
        THuffmanHeader h;
        if (!TryReadTreeHeader(data, treePos, h))
            break;
        info.trees.push_back(CHuffmanTree::FromBlob(h.blob, h.symbolBase, h.leafBits));
        treePos += 9 + h.blobSize;
    }

    for (std::size_t i = treePos; i + 4 <= data.size(); i += 4)
        info.tailWords.push_back(U32Le(data.data() + i));

    info.valid = (info.trees.size() == 3);
    return info;
}

TFaceMetInfo CFaceFile::ParseMetFile(std::string const& path)
{
    return ParseMet(ReadFile(path));
}

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
    if (data.size() < TFaceHeader::kSize)
        return file;

    for (std::size_t i = 0; i < TFaceHeader::kWordCount; ++i)
        file.header_.words[i] = U32Le(data.data() + i * 4);

    file.version_ = file.header_.words[0];
    file.dataOffset_ = static_cast<std::uint32_t>(TFaceHeader::kSize) + file.header_.words[0];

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
