// CHuffman.hpp - Huffman trees and dictionary decoding for Nav2 maps.
#pragma once

#include <cstddef>
#include <cstdint>
#include <istream>
#include <vector>

#include "nav2/CBitReader32.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

struct THuffmanNode {
    bool leaf = false;
    std::uint32_t symbol = 0;
    int first = -1;
    int second = -1;
};

/// Binary Huffman tree produced by TBitReader32::DecompressSubTree.
///
/// The compressed blob encodes one bit per node: 0 = leaf followed by
/// `leafBits` bits with an offset from `symbolBase`; 1 = internal node
/// followed by two subtrees. Code bits are inverted relative to construction
/// order: a 1 follows the first subtree and a 0 the second.
class CHuffmanTree {
public:
    static CHuffmanTree FromBlob(std::uint8_t const* blob, std::size_t size,
                                 std::uint32_t symbolBase, unsigned leafBits);
    static CHuffmanTree FromBlob(TBytes const& blob, std::uint32_t symbolBase,
                                 unsigned leafBits)
    {
        return FromBlob(blob.data(), blob.size(), symbolBase, leafBits);
    }

    std::uint32_t Decode(CBitReader32& reader) const;

    std::size_t NodeCount() const { return nodes_.size(); }
    int Root() const { return root_; }
    THuffmanNode const& Node(int index) const
    {
        return nodes_[static_cast<std::size_t>(index)];
    }

private:
    static int ParseSubtree(CBitReader32& reader,
                            std::vector<THuffmanNode>& nodes,
                            std::uint32_t symbolBase, unsigned leafBits);

    std::vector<THuffmanNode> nodes_;
    int root_ = -1;
};

struct THuffmanHeader {
    std::uint32_t symbolBase = 0;
    unsigned leafBits = 0;
    std::uint16_t blobSize = 0;
    std::uint16_t nodeCount = 0;
    TBytes blob;
};

/// CDictionaryDecoder from NavCore: a symbol dictionary used together with a
/// Huffman tree to expand codes into strings (names, POI attributes, ...).
///
/// Serialized form: a 16-byte header
///   u8 magic0 (1), u8 magic1 (1), u8 countBits, u8 symbolBits,
///   u32 symbolBase, u32 symbolCount, u32 compressedSize
/// followed by a bit stream of `compressedSize` bytes holding an entry count,
/// and for every entry its expansion length and symbols (all LSB-first).
/// Codes below `symbolBase` map to themselves; larger codes index the entry
/// table.
class CDictionaryDecoder {
public:
    CDictionaryDecoder() = default;

    /// Parse a serialized dictionary. On malformed input an invalid decoder
    /// is returned (`Valid() == false`). `consumed` receives the number of
    /// bytes the dictionary occupies.
    static CDictionaryDecoder FromBuffer(std::uint8_t const* data,
                                         std::size_t size,
                                         std::size_t* consumed = nullptr);

    bool Valid() const { return valid_; }
    std::uint32_t SymbolBase() const { return symbolBase_; }
    std::size_t EntryCount() const { return entries_.size(); }

    /// Expand one code into its symbols. Unknown codes yield an empty vector.
    std::vector<std::uint32_t> Decode(std::uint32_t code) const;

private:
    struct TEntry {
        std::uint32_t offset = 0;
        std::uint32_t count = 0;
    };

    bool valid_ = false;
    unsigned countBits_ = 0;
    unsigned symbolBits_ = 0;
    std::uint32_t symbolBase_ = 0;
    std::uint32_t symbolCount_ = 0;
    std::vector<std::uint32_t> symbols_;
    std::vector<TEntry> entries_;
};

/// Read the 9-byte packed header used by ReadTree(uchar const*, ...).
THuffmanHeader ReadHuffmanHeader(std::uint8_t const* data, std::size_t size);

/// Read the 10-byte file header used by the file-based ReadTree overloads.
THuffmanHeader ReadHuffmanHeaderPadded(std::uint8_t const* data, std::size_t size);

/// Read the 9-byte packed header plus blob from a stream.
THuffmanHeader ReadHuffmanHeader(std::istream& in);

/// Decode one Huffman string (TBitReader32::NextHuffmanString): codes are read
/// from `tree` until the terminator symbol 0, and each code is expanded through
/// `dictionary` when one is given. Returns the expanded symbols, capped at
/// `maxSymbols` (the Tdes::MaxLength).
///
/// The Tdes-level post-processing (the ">>" UTF-16 marker and
/// the switch to wide characters for symbols >= 0xA0) is not applied here.
std::vector<std::uint32_t> DecodeHuffmanString(CBitReader32& reader,
                                              CHuffmanTree const& tree,
                                              CDictionaryDecoder const* dictionary = nullptr,
                                              std::size_t maxSymbols = static_cast<std::size_t>(-1));

/// Full TBitReader32::NextHuffmanString post-processing, returning the bytes
/// that the Tdes layer would leave in the Tdes.
///
/// This reproduces the Tdes layer on top of DecodeHuffmanString: the ">>"
/// marker state machine (the rest of the string is then read as base-213 byte
/// pairs) and the switch to wide (16-bit) characters when a symbol >= 0xA0 is
/// seen. `maxLength` is the Tdes capacity in bytes; `utf16` mirrors the
/// the last parameter (treat every symbol as wide).
TBytes DecodeHuffmanTdes(CBitReader32& reader, CHuffmanTree const& tree,
                         CDictionaryDecoder const* dictionary = nullptr,
                         std::size_t maxLength = 0x100,
                         bool utf16 = false);

/// TBitReader32::NextHuffmanSubstring: decode exactly `symbolCount` output
/// characters with the same Tdes state machine as DecodeHuffmanTdes. The
/// ">>" marker and a pending wide-character half do not count as output.
TBytes DecodeHuffmanSubstring(CBitReader32& reader, CHuffmanTree const& tree,
                              std::size_t symbolCount,
                              std::size_t maxLength = 0x100,
                              bool utf16 = false);

} // namespace nav2
