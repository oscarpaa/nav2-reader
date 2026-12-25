// CHouseNumberFile.cpp - reader for housenrs.dat.
#include "nav2/CHouseNumberFile.hpp"

#include <stdexcept>

#include "nav2/CBitReader32.hpp"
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

CHouseNumberFile CHouseNumberFile::FromBuffer(TBytes const& data)
{
    CHouseNumberFile file;
    if (data.size() < 0x28)
        return file;

    CBitReader32 reader(data.data(), data.size(), 0, 0);
    file.header_.field00 = reader.NextBits(16);
    file.header_.field04 = reader.NextBits(32);
    file.header_.field08 = reader.NextBits(32);
    file.header_.field0c = reader.NextBits(32);
    file.header_.field10 = reader.NextBits(32);
    file.header_.field14 = reader.NextBits(32);
    file.header_.field18 = reader.NextBits(32);
    file.header_.field1c = reader.NextBits(8);
    file.header_.field20 = reader.NextBits(8);
    file.header_.field24 = reader.NextBits(32);
    file.header_.field28 = reader.NextBits(32);
    (void)reader.NextBits(32);

    std::size_t offset = static_cast<std::size_t>(file.header_.field08 >> 3);
    if (offset > data.size())
        return file;

    // Name table (UTF-16LE null-terminated strings) before the tree block.
    std::size_t treeOffset = 0;
    bool found = false;
    std::size_t scanStart = offset;
    for (std::size_t i = scanStart; i + 9 < data.size() && i < scanStart + 2000000; ++i) {
        std::size_t j = i;
        bool ok = true;
        for (int t = 0; t < 6; ++t) {
            THuffmanHeader h;
            if (!TryReadTreeHeader(data, j, h)) { ok = false; break; }
            j += 9 + h.blobSize;
        }
        if (ok) { treeOffset = i; found = true; break; }
    }
    if (!found)
        return file;

    // Decode name strings between offset and treeOffset.
    std::size_t n = offset;
    while (n + 1 < treeOffset) {
        std::string name;
        bool any = false;
        while (n + 1 < treeOffset) {
            std::uint16_t const ch = static_cast<std::uint16_t>(data[n] | (static_cast<std::uint16_t>(data[n + 1]) << 8));
            n += 2;
            if (ch == 0)
                break;
            any = true;
            if (ch < 0x80)
                name.push_back(static_cast<char>(ch));
            else
                name.push_back('?');
        }
        if (any)
            file.names_.push_back(name);
        if (file.names_.size() >= file.header_.field0c && file.header_.field0c != 0)
            break;
    }

    offset = treeOffset;
    if (!ReadTreeAt(data, offset, file.trees_.tree0)) return file;
    if (!ReadTreeAt(data, offset, file.trees_.tree1)) return file;
    if (!ReadTreeAt(data, offset, file.trees_.tree2)) return file;
    if (!ReadTreeAt(data, offset, file.trees_.tree3)) return file;
    if (!ReadTreeAt(data, offset, file.trees_.tree4)) return file;
    if (!ReadTreeAt(data, offset, file.trees_.tree5)) return file;

    file.dataBitOffset_ = offset * 8;
    file.payload_.assign(data.begin() + static_cast<std::ptrdiff_t>(offset), data.end());
    file.valid_ = true;
    return file;
}

CHouseNumberFile CHouseNumberFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

bool CHouseNumberFile::DecodeRanges(std::size_t byteOffset,
                                    std::vector<THouseNumberRange>& out) const
{
    out.clear();
    if (!valid_ || byteOffset >= payload_.size())
        return false;
    if (trees_.tree0.NodeCount() == 0 || trees_.tree1.NodeCount() == 0
        || trees_.tree3.NodeCount() == 0 || trees_.tree4.NodeCount() == 0)
        return false;

    CBitReader32 reader(payload_.data(), payload_.size(), byteOffset, 0);
    std::uint32_t const count = trees_.tree0.Decode(reader);
    if (count > 256)
        return false;

    for (std::uint32_t i = 0; i < count; ++i) {
        std::uint32_t const v = trees_.tree1.Decode(reader);
        THouseNumberRange range;
        range.type = (v >> 1) & 0x3u;
        range.leftSide = (v & 0x8u) != 0;
        bool const reverse = (v & 1u) != 0;
        bool const hasAlpha = (v & 0x40u) != 0;
        range.hasAlphaTemplate = hasAlpha;

        if ((v & 0x20u) == 0) {
            std::uint32_t w = trees_.tree3.Decode(reader);
            std::uint32_t first = (w > 1) ? (reader.NextBits(w - 1) | (1u << (w - 1))) : w;
            std::uint32_t w2 = trees_.tree4.Decode(reader);
            std::uint32_t last = (w2 > 1) ? (reader.NextBits(w2 - 1) | (1u << (w2 - 1))) : w2;
            if (range.type == 0) {
                first <<= 1;
                last <<= 1;
            } else if (range.type == 1) {
                first = first * 2 - 1;
                last <<= 1;
            }
            if (!reverse) {
                range.first = first;
                range.last = first + last;
            } else {
                range.first = first;
                range.last = first - last;
            }
            if (hasAlpha) {
                // Skip alpha template bytes: length-prefixed string encoded via tree5/bytes.
                // Best-effort: read a small marker and bail on complex cases.
                return false;
            }
            if ((v & 0x10u) != 0) {
                // Combined range split marker; keep the decoded base range.
            }
        } else {
            // List/delta encoded range.
            std::uint32_t const itemCount = trees_.tree2.Decode(reader);
            std::uint32_t w = trees_.tree3.Decode(reader);
            std::uint32_t first = (w > 1) ? (reader.NextBits(static_cast<int>(w))) : 0;
            (void)first;
            if (hasAlpha)
                return false;
            std::uint32_t prev = first;
            for (std::uint32_t j = 1; j < itemCount; ++j) {
                if (range.type == 3) {
                    (void)reader.NextBits(1);
                }
                std::uint32_t dw = trees_.tree4.Decode(reader);
                std::int32_t delta = static_cast<std::int32_t>(reader.NextBits(static_cast<int>(dw)));
                if (!reverse)
                    prev = static_cast<std::uint32_t>(static_cast<std::int32_t>(prev) + delta);
                else
                    prev = static_cast<std::uint32_t>(static_cast<std::int32_t>(prev) - delta);
                if (hasAlpha)
                    return false;
            }
            range.first = first;
            range.last = prev;
        }
        out.push_back(range);
    }
    return true;
}

} // namespace nav2
