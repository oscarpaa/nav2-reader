// CHouseNumberFile.hpp - reader for housenrs.dat.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/CHuffman.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header of a housenrs.dat file.
struct THouseNumberHeader {
    std::uint32_t field00 = 0;
    std::uint32_t field04 = 0;
    std::uint32_t field08 = 0;
    std::uint32_t field0c = 0;
    std::uint32_t field10 = 0;
    std::uint32_t field14 = 0;
    std::uint32_t field18 = 0;
    std::uint32_t field1c = 0;
    std::uint32_t field20 = 0;
    std::uint32_t field24 = 0;
    std::uint32_t field28 = 0;
};

/// One decoded house number range.
struct THouseNumberRange {
    std::uint32_t type = 0;      ///< 0=even,1=odd,2=mixed
    bool leftSide = false;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    bool hasAlphaTemplate = false;
};

/// Huffman trees used for house number decoding.
struct THouseNumberTrees {
    CHuffmanTree tree0;
    CHuffmanTree tree1;
    CHuffmanTree tree2;
    CHuffmanTree tree3;
    CHuffmanTree tree4;
    CHuffmanTree tree5;
};

/// Provides access to the contents of housenrs.dat.
class CHouseNumberFile {
public:
    static CHouseNumberFile FromBuffer(TBytes const& data);
    static CHouseNumberFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    THouseNumberHeader const& Header() const { return header_; }
    THouseNumberTrees const& Trees() const { return trees_; }
    std::vector<std::string> const& Names() const { return names_; }
    std::size_t DataBitOffset() const { return dataBitOffset_; }

    bool DecodeRanges(std::size_t byteOffset,
                      std::vector<THouseNumberRange>& out) const;

private:
    bool valid_ = false;
    THouseNumberHeader header_;
    THouseNumberTrees trees_;
    std::vector<std::string> names_;
    std::size_t dataBitOffset_ = 0;
    TBytes payload_;
};

} // namespace nav2
