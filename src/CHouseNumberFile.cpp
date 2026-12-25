// CHouseNumberFile.cpp - reader for housenrs.dat.
#include "nav2/CHouseNumberFile.hpp"

#include "nav2/CBitReader32.hpp"
#include "nav2/CHuffman.hpp"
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

bool CHouseNumberFile::DecodeRanges(std::size_t byteOffset,
                                    THouseNumberTrees const& trees,
                                    std::vector<THouseNumberRange>& out) const
{
    out.clear();
    if (!valid_ || byteOffset >= payload_.size())
        return false;
    if (trees.countTree.NodeCount() == 0 || trees.rangeTypeTree.NodeCount() == 0
        || trees.numberWidthTree.NodeCount() == 0 || trees.numberWidth2Tree.NodeCount() == 0)
        return false;

    CBitReader32 reader(payload_.data(), payload_.size(), byteOffset, 0);
    std::uint32_t const count = trees.countTree.Decode(reader);
    if (count > 256)
        return false;

    for (std::uint32_t i = 0; i < count; ++i) {
        std::uint32_t const v = trees.rangeTypeTree.Decode(reader);
        THouseNumberRange range;
        range.type = (v >> 1) & 0x3u;
        range.leftSide = (v & 0x8u) != 0;
        bool const reverse = (v & 1u) != 0;
        bool const hasAlpha = (v & 0x40u) != 0;
        range.hasAlphaTemplate = hasAlpha;

        if ((v & 0x20u) == 0) {
            std::uint32_t w = trees.numberWidthTree.Decode(reader);
            std::uint32_t first = (w > 1) ? (reader.NextBits(w - 1) | (1u << (w - 1))) : w;
            std::uint32_t w2 = trees.numberWidth2Tree.Decode(reader);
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
                // Alpha template present: skip as a free-form string.
                // The free-form encoding is variable; bail out safely.
                return false;
            }
        } else {
            // Combined/complex range encoding is not fully mapped.
            return false;
        }
        out.push_back(range);
    }
    return true;
}

} // namespace nav2
