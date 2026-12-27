// CLineFile.hpp - Nav2 line/road graph layer (cline.dat).
//
// The line file stores, for each node, the list of outgoing lines as a
// Huffman-coded count followed by one (direction bit, node-id delta) pair per
// line. A delta equal to the all-ones sentinel is followed by a raw
// `rawDeltaBits`-wide node-id difference. Line records for a node start at
// LineFileBitPosition(TNodeRec), which is derived from the node's page
// descriptor and the average line bits per node page.
//
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "nav2/CBitReader32.hpp"
#include "nav2/CData.hpp"
#include "nav2/CHuffman.hpp"
#include "nav2/TBytes.hpp"
#include "nav2/TLaneInformation.hpp"

namespace nav2 {

/// One outgoing line from a node.
struct TLineEnd {
    bool backward = false;       ///< direction bit of the line entry
    std::uint32_t delta = 0;     ///< node-id difference to the other end
    std::uint32_t targetId = 0;  ///< resolved end-node id
};

/// Parameters of the line index inside the decrypted .meta.
struct TLineFileInfo {
    unsigned int shift = 0;                  ///< nodes per page = 1 << shift
    std::uint32_t mask = 0;                  ///< (1 << shift) - 1
    unsigned int rawDeltaBits = 0;           ///< width of the escape delta
    std::uint32_t avgLineBitsPerPage = 0;    ///< average cline.dat bits per node page
    std::uint32_t deltaEscape = 0;           ///< Huffman sentinel for raw deltas

    std::vector<std::uint32_t> lineResiduals; ///< first uint32 of each node descriptor
    std::vector<std::int32_t> lineBitOffsets; ///< -(d4 & 0x7ffff) of each descriptor
    std::vector<std::uint32_t> pageTotalBits; ///< cline.dat bits per node page
    std::vector<std::int64_t> pageStartBits;  ///< cumulative cline.dat start bit per page

    CHuffmanTree countTree;
    CHuffmanTree deltaTree;
    CHuffmanTree classTree;   ///< CData+0x39d4, tree #1
    CHuffmanTree flagsTree;   ///< CData+0x39d8, tree #2
    CHuffmanTree nameRefTree; ///< CData+0x39dc, tree #3
    CHuffmanTree speedTree;   ///< CData+0x3a44 (speed code tree)
    CHuffmanTree shapeDeltaTree; ///< tree #12
    CHuffmanTree shapeCountTree;
    CHuffmanTree laneSignTree;
    CHuffmanTree lanePrimaryTree;
    CHuffmanTree laneSecondaryTree;
    CHuffmanTree laneCountTree;
    CHuffmanTree laneArrowFlagsTree;
    std::array<CHuffmanTree, 48> trees{}; ///< all line-file Huffman trees
    unsigned int shapeDeltaWidth = 0;
    unsigned int laneArrowExtraBits = 0;
    unsigned int speedCodeCount = 0; ///< number of speed codes per line
    unsigned int nameRefEscapeBits = 0; ///< CData+0x3668
    unsigned int nameIdWidth = 1;        ///< bit width for name id records
    unsigned int routeNumberWidth = 0;   ///< bit width for route number records
    std::size_t countTreeOffset = 0;
    std::size_t deltaTreeOffset = 0;
    std::size_t speedTreeOffset = 0;
    bool extraFieldEnabled = false;     ///< CData+0x3804
    bool splitClassAndFlags = false;    ///< CData+0x3874: separate flags tree when non-zero
    std::uint32_t version = 0;          ///< map format version
    bool valid = false;
};

/// Decoded line attributes following the upto list in cline.dat.
/// Field names follow the TLineRec layout.
struct TLineShapePoint {
    std::int32_t dx = 0;
    std::int32_t dy = 0;
};

struct TLineProperties {
    std::uint32_t roadClass = 0;   ///< class code & 0xf
    std::uint32_t subClass = 0;    ///< (class code >> 8) & 7
    std::uint32_t flags = 0;       ///< tree #2 code, >> 11
    std::uint32_t extra = 0;       ///< optional 3-bit field (class < 9)
    std::uint32_t nameRef = 0;     ///< tree #3 code (0 = raw escape)
    std::uint32_t speedCodes[2] = {}; ///< raw speed Huffman codes
    std::uint32_t targetId = 0;    ///< other end node of the line
    bool backward = false;
    std::uint32_t rawFlags = 0;
    std::uint32_t rawClassCode = 0;
    bool ferry = false;
    std::vector<TLineShapePoint> shapePoints;
};

/// Reader for the line graph of one Nav2 map.
class CLineFile {
public:
    static constexpr std::uint32_t kNoLine = 0xffffffffu;
    /// Maximum number of lines attached to one node (the count-tree alphabet).
    static constexpr std::uint32_t kMaxLinesPerNode = 64;

    CLineFile() = default;
    CLineFile(TBytes cline, TLineFileInfo info);

    bool Valid() const { return valid_; }
    TLineFileInfo const& Info() const { return info_; }

    /// CData::LineFileBitPosition(TNodeRec const&) @ 0x83a970.
    std::int64_t LineFileBitPosition(TNodeRec const& node) const;

    /// CData::GetUptoIDs(TNodeRec const&, unsigned int*) @ 0x83aae8.
    /// When `endBit` is not null it receives the bit position right after the
    /// last decoded entry (the start of the line properties).
    bool GetUptoIDs(TNodeRec const& node, std::vector<TLineEnd>& out,
                    std::int64_t* endBit = nullptr) const;

    /// Decodes the line properties that follow the upto list for `node`
    /// (CData::ResolveLinesFromNodeIntermediate @ 0x842420, first fields).
    bool GetLineProperties(TNodeRec const& node,
                           std::vector<TLineProperties>& out,
                           std::int64_t* endBit = nullptr,
                           std::int64_t nextNodeBitPosition = -1) const;

    /// Decodes lane guidance information for the line `lineIndex` of `node`.
    /// Returns an invalid TLaneInformation when lane data is not present.
    bool GetLaneInformation(TNodeRec const& node,
                            std::size_t lineIndex,
                            TLaneInformation& out) const;

    /// CData::GetLineNr(unsigned int, unsigned int) @ 0x83b7cc.
    /// Returns the line index from `nodeId` towards `targetId`, or kNoLine.
    std::uint32_t GetLineNr(std::uint32_t nodeId, std::uint32_t targetId,
                            CData const& data) const;

    /// Locate the count and delta Huffman trees and the average line bits per
    /// page in the decrypted .meta, using cnode.dat and cline.dat to score
    /// candidate combinations against real node coordinates and block layout.
    static TLineFileInfo Locate(TBytes const& meta, CData const& data,
                                TBytes const& cline,
                                std::uint32_t version);

private:
    TBytes cline_;
    TLineFileInfo info_;
    bool valid_ = false;
};

} // namespace nav2
