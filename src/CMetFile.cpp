// CMetFile.cpp - reader for .met map metadata files.
#include "nav2/CMetFile.hpp"

#include <stdexcept>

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

bool ReadTreeAt(TBytes const& data, std::size_t& offset, CHuffmanTree& out)
{
    THuffmanHeader header;
    if (!TryReadTreeHeader(data, offset, header))
        return false;
    out = CHuffmanTree::FromBlob(header.blob, header.symbolBase, header.leafBits);
    offset += 9 + header.blobSize;
    return true;
}

} // namespace

CMetFile CMetFile::FromBuffer(TBytes const& data)
{
    CMetFile file;
    if (data.size() < 4)
        return file;
    file.headerValue_ = U32Le(data.data());
    if (data.size() > 4)
        file.formatFlag_ = data[4];

    // Extract the primary source name (null-terminated ASCII) when present.
    if (data.size() > 5) {
        std::size_t i = 5;
        std::string name;
        while (i < data.size() && data[i] != 0) {
            unsigned char const c = data[i];
            if (c >= 32 && c < 127)
                name.push_back(static_cast<char>(c));
            else
                break;
            ++i;
        }
        if (name.size() >= 3)
            file.sourceName_ = name;
    }

    std::string current;
    for (std::size_t i = 4; i < data.size(); ++i) {
        unsigned char const c = data[i];
        if (c == 0) {
            if (current.size() >= 3)
                file.strings_.push_back(current);
            current.clear();
        } else if (c >= 32 && c < 127) {
            current.push_back(static_cast<char>(c));
        } else {
            if (current.size() >= 3)
                file.strings_.push_back(current);
            current.clear();
        }
    }
    if (current.size() >= 3)
        file.strings_.push_back(current);

    // Locate the Huffman tree chain: scan for the first tree header, then
    // read the consecutive trees that follow it.
    std::size_t offset = 0;
    bool treeStartFound = false;
    while (offset + 9 <= data.size()) {
        THuffmanHeader header;
        if (TryReadTreeHeader(data, offset, header)) {
            treeStartFound = true;
            break;
        }
        ++offset;
    }
    std::size_t endOffset = 0;
    if (treeStartFound) {
        std::size_t pos = offset;
        while (pos + 9 <= data.size()) {
            THuffmanHeader header;
            if (!TryReadTreeHeader(data, pos, header))
                break;
            CHuffmanTree tree;
            if (!ReadTreeAt(data, pos, tree))
                break;
            file.trees_.push_back(tree);
            endOffset = pos;
        }
    }
    if (endOffset + 4 <= data.size()) {
        for (std::size_t i = endOffset; i + 4 <= data.size(); i += 4)
            file.tailWords_.push_back(U32Le(data.data() + i));
    }

    file.valid_ = true;
    return file;
}

CMetFile CMetFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2
