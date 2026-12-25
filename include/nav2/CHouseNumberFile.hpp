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
    static constexpr std::size_t kSize = 32;
    static constexpr std::size_t kWordCount = kSize / 4;

    std::array<std::uint32_t, kWordCount> words{};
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
    CHuffmanTree countTree;
    CHuffmanTree rangeTypeTree;
    CHuffmanTree count2Tree;
    CHuffmanTree numberWidthTree;
    CHuffmanTree numberWidth2Tree;
};

/// Provides access to the contents of housenrs.dat.
class CHouseNumberFile {
public:
    static CHouseNumberFile FromBuffer(TBytes const& data);
    static CHouseNumberFile FromFile(std::string const& path);

    bool Valid() const { return valid_; }
    THouseNumberHeader const& Header() const { return header_; }
    TBytes const& Payload() const { return payload_; }
    TBytes const& Data() const { return data_; }

    /// Decodes house number ranges from a bitstream position in the payload.
    bool DecodeRanges(std::size_t byteOffset,
                      THouseNumberTrees const& trees,
                      std::vector<THouseNumberRange>& out) const;

private:
    bool valid_ = false;
    THouseNumberHeader header_;
    TBytes payload_;
    TBytes data_;
};

} // namespace nav2
