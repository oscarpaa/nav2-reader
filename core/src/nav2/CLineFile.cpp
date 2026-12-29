// CLineFile.cpp - Nav2 line/road graph reader.
#include "nav2/CLineFile.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace nav2 {

namespace {

constexpr std::size_t kDescriptorSize = 22;
constexpr std::uint32_t kDefaultDeltaEscape = 0x3ffu;
/// Index of CData+0x3a18 (node delta tree) in the contiguous tree block.
constexpr std::size_t kDeltaTreeIndex = 19;

std::uint32_t LoadU32(TBytes const& data, std::size_t offset)
{
    return U32Le(data.data() + offset);
}

struct TCandidateTree {
    std::size_t offset = 0;
    std::uint16_t blobSize = 0;
    std::uint8_t leafBits = 0;
    CHuffmanTree tree;
    std::vector<std::uint32_t> leaves;
};

/// Enumerate the contiguous serialized tree block read by
/// CData::ReadHuffmanTrees. TBitReader32::ReadTree validates only that
/// `blobSize + 9 <= size`, so stepping by 9 + blobSize reproduces the block
std::vector<TCandidateTree> FindTrees(TBytes const& meta)
{
    // Only the blob size is needed to step from one serialized tree to the
    // next (TBitReader32::ReadTree). Follow the chain from every plausible
    // header and keep the longest run.
    std::vector<std::uint16_t> blobSizes(meta.size(), 0);
    for (std::size_t offset = 0; offset + 9 <= meta.size(); ++offset) {
        THuffmanHeader header;
        try {
            header = ReadHuffmanHeader(meta.data() + offset, meta.size() - offset);
        } catch (std::runtime_error const&) {
            continue;
        }
        if (header.blobSize == 0 || header.blobSize > meta.size() - offset - 9
            || header.leafBits == 0 || header.leafBits > 16
            || header.symbolBase > 0x100000 || header.nodeCount < 3
            || (header.nodeCount & 1) == 0) {
            continue;
        }
        CBitReader32 reader(header.blob.data(), header.blob.size());
        std::size_t pending = 1;
        std::size_t leaves = 0;
        bool ok = true;
        while (pending > 0 && ok) {
            --pending;
            if (reader.NextBits(1) == 0) {
                reader.NextBits(header.leafBits);
                ++leaves;
            } else {
                pending += 2;
            }
        }
        if (ok && pending == 0 && leaves >= 2 && leaves <= 4096) {
            blobSizes[offset] = header.blobSize;
        }
    }
    std::vector<std::size_t> bestChain;
    for (std::size_t offset = 0; offset + 9 <= meta.size(); ++offset) {
        if (blobSizes[offset] == 0)
            continue;
        std::vector<std::size_t> chain;
        std::size_t position = offset;
        while (position + 9 <= meta.size() && blobSizes[position] != 0) {
            chain.push_back(position);
            position += 9 + blobSizes[position];
        }
        if (chain.size() > bestChain.size())
            bestChain = std::move(chain);
    }

    std::vector<TCandidateTree> result;
    for (std::size_t offset : bestChain) {
        THuffmanHeader const header =
            ReadHuffmanHeader(meta.data() + offset, meta.size() - offset);
        if (header.leafBits == 0 || header.leafBits > 16
            || header.symbolBase > 0x100000 || header.nodeCount < 3
            || (header.nodeCount & 1) == 0) {
            continue;
        }
        CBitReader32 reader(header.blob.data(), header.blob.size());
        std::size_t pending = 1;
        std::vector<std::uint32_t> leaves;
        bool ok = true;
        while (pending > 0 && ok) {
            --pending;
            if (reader.NextBits(1) == 0) {
                leaves.push_back(header.symbolBase
                                 + reader.NextBits(header.leafBits));
            } else {
                pending += 2;
            }
        }
        if (!ok || pending != 0 || leaves.size() < 2 || leaves.size() > 4096) {
            continue;
        }

        TCandidateTree candidate;
        candidate.offset = offset;
        candidate.blobSize = header.blobSize;
        candidate.leafBits = header.leafBits;
        candidate.tree =
            CHuffmanTree::FromBlob(header.blob.data(), header.blob.size(),
                                   header.symbolBase, header.leafBits);
        candidate.leaves = std::move(leaves);
        result.push_back(std::move(candidate));
    }
    return result;
}

/// Fill the per-page line fields of TLineFileInfo.
void BuildPageTables(TBytes const& meta, CData const& data,
                     std::uint32_t avgBitsPerPage, TLineFileInfo& info,
                     std::uint64_t totalClineBits = 0)
{
    std::size_t const offset = data.DescriptorOffset();
    std::uint32_t const pages = data.PageCount();
    info.lineResiduals.resize(pages);
    info.lineBitOffsets.resize(pages);
    info.pageTotalBits.resize(pages);
    info.pageStartBits.resize(pages);
    if (offset + kDescriptorSize * pages > meta.size())
        return;

    const std::uint32_t impliedAvg = (pages > 0 && totalClineBits > 0)
        ? static_cast<std::uint32_t>(totalClineBits / pages) : 0;
    const std::uint32_t explicitAvg =
        (offset >= 4) ? LoadU32(meta, offset - 4) : 0;
    const bool useResidual =
        (explicitAvg >= impliedAvg / 2 && explicitAvg <= impliedAvg * 2);

    std::int64_t cumulative = 0;
    for (std::uint32_t page = 0; page < pages; ++page) {
        std::size_t const position = offset + kDescriptorSize * page;
        std::uint32_t const raw = LoadU32(meta, position);
        if (useResidual) {
            const std::int64_t pageStart = static_cast<std::int64_t>(page) * avgBitsPerPage
                                         + static_cast<std::int64_t>(static_cast<std::int32_t>(raw));
            info.pageStartBits[page] = pageStart;
            info.lineResiduals[page] = static_cast<std::uint32_t>(static_cast<std::int32_t>(raw));
        } else {
            cumulative += static_cast<std::int64_t>(raw);
            info.pageStartBits[page] = cumulative;
            info.lineResiduals[page] = static_cast<std::uint32_t>(
                static_cast<std::int32_t>(cumulative
                                          - static_cast<std::int64_t>(page)
                                                * static_cast<std::int64_t>(avgBitsPerPage)));
        }
        info.lineBitOffsets[page] =
            -static_cast<std::int32_t>(LoadU32(meta, position + 16) & 0x7ffffu);
    }

    for (std::uint32_t page = 0; page < pages; ++page) {
        if (page + 1 < pages) {
            const std::int64_t d = info.pageStartBits[page + 1] - info.pageStartBits[page];
            info.pageTotalBits[page] = (d > 0)
                ? static_cast<std::uint32_t>(std::min<std::int64_t>(d, 0xFFFFFFFF))
                : avgBitsPerPage;
        } else if (totalClineBits > static_cast<std::uint64_t>(
                       std::max<std::int64_t>(0, info.pageStartBits[page]))) {
            info.pageTotalBits[page] =
                static_cast<std::uint32_t>(totalClineBits
                    - static_cast<std::uint64_t>(std::max<std::int64_t>(0, info.pageStartBits[page])));
        } else {
            info.pageTotalBits[page] = avgBitsPerPage;
        }
    }
}

TLineFileInfo FinishLocate(TBytes const& meta, CData const& data,
                           TBytes const& cline, TLineFileInfo info,
                           std::uint32_t avgBitsPerPage,
                           std::uint32_t version)
{
    info.avgLineBitsPerPage = avgBitsPerPage;
    info.version = version;
    info.valid = true;
    BuildPageTables(meta, data, avgBitsPerPage, info,
                    static_cast<std::uint64_t>(cline.size()) * 8u);
    CLineFile const trial(cline, info);
    if (!trial.Valid())
        return {};
    return info;
}

} // namespace

CLineFile::CLineFile(TBytes cline, TLineFileInfo info)
    : cline_(std::move(cline))
    , info_(std::move(info))
{
    valid_ = info_.valid && !cline_.empty()
             && info_.lineResiduals.size() == info_.pageTotalBits.size()
             && info_.lineResiduals.size() == info_.lineBitOffsets.size();
}

std::int64_t CLineFile::LineFileBitPosition(TNodeRec const& node) const
{
    if (!valid_)
        return -1;
    std::uint32_t const page = node.id >> info_.shift;
    if (page >= info_.lineResiduals.size())
        return -1;
    std::uint32_t const index = node.id & info_.mask;

    std::int64_t const withinPage =
        (static_cast<std::int64_t>(index)
         * static_cast<std::int64_t>(static_cast<std::int32_t>(
             info_.pageTotalBits[page]))) >> info_.shift;
    std::int64_t const pageStart =
        page < info_.pageStartBits.size()
            ? info_.pageStartBits[page]
            : static_cast<std::int64_t>(page)
                  * static_cast<std::int64_t>(info_.avgLineBitsPerPage)
                  + static_cast<std::int64_t>(static_cast<std::int32_t>(
                      info_.lineResiduals[page]));
    return pageStart + info_.lineBitOffsets[page] + withinPage + node.field0c;
}

bool CLineFile::GetUptoIDs(TNodeRec const& node,
                           std::vector<TLineEnd>& out,
                           std::int64_t* endBit) const
{
    out.clear();
    std::int64_t const bitPosition = LineFileBitPosition(node);
    if (bitPosition < 0)
        return false;

    std::size_t const byteOffset = static_cast<std::size_t>(bitPosition >> 3);
    if (byteOffset + 0x20 >= cline_.size())
        return false;

    CBitReader32 reader(cline_.data(), cline_.size(), byteOffset,
                        static_cast<std::size_t>(bitPosition & 7));
    std::uint32_t const count = info_.countTree.Decode(reader);
    if (count < 1 || count > kMaxLinesPerNode)
        return false;

    out.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        bool const backward = reader.NextBits(1) != 0;
        std::uint32_t delta = info_.deltaTree.Decode(reader);
        if (delta == info_.deltaEscape)
            delta = reader.NextBits(info_.rawDeltaBits);
        if (backward && delta > node.id)
            return false;
        std::uint32_t const target = backward ? (node.id - delta) : (node.id + delta);
        out.push_back(TLineEnd{backward, delta, target});
    }
    if (endBit)
        *endBit = static_cast<std::int64_t>(reader.BitPosition());
    return true;
}

bool CLineFile::GetLineProperties(TNodeRec const& node,
                                  std::vector<TLineProperties>& out,
                                  std::int64_t* endBit,
                                  std::int64_t nextNodeBitPosition) const
{
    out.clear();
    if (!valid_)
        return false;

    std::vector<TLineEnd> ends;
    std::int64_t listEndBit = 0;
    if (!GetUptoIDs(node, ends, &listEndBit))
        return false;

    std::size_t const byteOffset = static_cast<std::size_t>(listEndBit >> 3);
    if (byteOffset + 0x20 >= cline_.size())
        return false;
    CBitReader32 reader(cline_.data(), cline_.size(), byteOffset,
                        static_cast<std::size_t>(listEndBit & 7));

    out.reserve(ends.size());
    std::uint32_t lastNameId = 0xffffffffu;
    std::uint32_t lastRouteNumberId = 0xffffffffu;
    for (std::size_t i = 0; i < ends.size(); ++i) {
        std::uint32_t const code = info_.classTree.Decode(reader);
        TLineProperties properties;
        properties.roadClass = code & 0xfu;
        properties.subClass = (code >> 8) & 7u;
        properties.rawClassCode = code;
        std::uint32_t rawFlags = code;
        if (info_.splitClassAndFlags)
            rawFlags = info_.flagsTree.Decode(reader);
        properties.rawFlags = rawFlags;
        properties.flags = rawFlags >> 11;
        if (properties.roadClass < 9 && info_.extraFieldEnabled)
            properties.extra = reader.NextBits(3);
        properties.nameRef = info_.nameRefTree.Decode(reader);
        if (properties.nameRef == 0 && info_.nameRefEscapeBits > 0)
            properties.nameRef = reader.NextBits(info_.nameRefEscapeBits);
        for (unsigned int s = 0; s < info_.speedCodeCount && s < 2; ++s) {
            std::uint32_t const speedCode = info_.speedTree.Decode(reader);
            properties.speedCodes[s] =
                (s == 0 && speedCode == 0x100u) ? info_.speedTree.Decode(reader) : speedCode;
        }
        if ((properties.flags & 0x20u) != 0)
            return false;
        if ((properties.flags & 0x1000u) != 0)
            return false;
        if (ends[i].targetId <= node.id) {
            std::uint32_t nameId = 0xffffffffu;
            if (info_.version >= 720) {
                const bool hasName = reader.NextBits(1) != 0;
                if (hasName) {
                    nameId = reader.NextBits(info_.nameIdWidth);
                    const std::uint32_t allOnes =
                        (info_.nameIdWidth >= 32) ? 0xffffffffu : ((1u << info_.nameIdWidth) - 1u);
                    if (nameId == allOnes)
                        nameId = 0xffffffffu;
                    lastNameId = nameId;
                } else {
                    nameId = lastNameId;
                }
            } else {
                nameId = reader.NextBits(info_.nameIdWidth);
                const std::uint32_t allOnes =
                    (info_.nameIdWidth >= 32) ? 0xffffffffu : ((1u << info_.nameIdWidth) - 1u);
                if (nameId == allOnes)
                    nameId = 0xffffffffu;
            }

            if (info_.version >= 720) {
                const bool hasRoute = reader.NextBits(1) != 0;
                if (hasRoute) {
                    if (lastRouteNumberId == 0xffffffffu || reader.NextBits(1) != 0) {
                        lastRouteNumberId = (info_.routeNumberWidth > 0)
                            ? reader.NextBits(info_.routeNumberWidth)
                            : 0;
                    }
                } else {
                    lastRouteNumberId = 0xffffffffu;
                }
            } else {
                const std::uint32_t routePresent = reader.NextBits(1);
                if (routePresent != 0 && info_.routeNumberWidth > 0)
                    (void)reader.NextBits(info_.routeNumberWidth);
            }

            if (nameId != 0xffffffffu) {
                const std::uint32_t extra = reader.NextBits(1);
                if (extra != 0 && info_.nameIdWidth > 0)
                    (void)reader.NextBits(info_.nameIdWidth);
            }
        }
        properties.targetId = ends[i].targetId;
        properties.backward = ends[i].backward;
        properties.ferry = (properties.roadClass >= 8);
        out.push_back(properties);
    }
    (void)reader.NextBits(1);

    // Shape points (only stored for lines where targetId <= node.id).
    for (std::size_t i = 0; i < out.size(); ++i) {
        if ((out[i].flags & 0x40u) == 0)
            continue;
        if (ends[i].targetId > node.id)
            continue;
        if (info_.shapeCountTree.NodeCount() == 0
            || info_.shapeDeltaTree.NodeCount() == 0
            || info_.shapeDeltaWidth == 0) {
            break;
        }
        std::uint32_t const pointCount = info_.shapeCountTree.Decode(reader);
        out[i].shapePoints.reserve(pointCount);
        for (std::uint32_t p = 0; p < pointCount; ++p) {
            bool const negX = reader.NextBits(1) != 0;
            std::uint32_t v = info_.shapeDeltaTree.Decode(reader);
            if (v == info_.deltaEscape)
                v = reader.NextBits(info_.shapeDeltaWidth);
            const std::int32_t dx = negX ? -static_cast<std::int32_t>(v) : static_cast<std::int32_t>(v);

            bool const negY = reader.NextBits(1) != 0;
            v = info_.shapeDeltaTree.Decode(reader);
            if (v == info_.deltaEscape)
                v = reader.NextBits(info_.shapeDeltaWidth);
            const std::int32_t dy = negY ? -static_cast<std::int32_t>(v) : static_cast<std::int32_t>(v);

            out[i].shapePoints.push_back(TLineShapePoint{dx, dy});
        }
    }

    const std::int64_t decodedEnd = static_cast<std::int64_t>(reader.BitPosition());
    if (nextNodeBitPosition >= 0
        && ((node.id + 1) >> info_.shift) == (node.id >> info_.shift)) {
        const std::int64_t gap = nextNodeBitPosition - decodedEnd;
        if (gap < -8 || gap > 4096)
            return false;
    }
    if (endBit)
        *endBit = decodedEnd;
    return true;
}

std::uint32_t CLineFile::GetLineNr(std::uint32_t nodeId,
                                   std::uint32_t targetId,
                                   CData const& data) const
{
    TNodeRec node;
    if (!data.GetNode(nodeId, node))
        return kNoLine;
    std::vector<TLineEnd> ends;
    if (!GetUptoIDs(node, ends))
        return kNoLine;
    for (std::uint32_t index = 0; index < ends.size(); ++index) {
        if (ends[index].targetId == targetId)
            return index;
    }
    return kNoLine;
}

bool CLineFile::GetLaneInformation(TNodeRec const& node,
                                   std::size_t lineIndex,
                                   TLaneInformation& out) const
{
    out = TLaneInformation{};
    if (!valid_)
        return false;

    std::vector<TLineEnd> ends;
    std::int64_t listEndBit = 0;
    if (!GetUptoIDs(node, ends, &listEndBit))
        return false;
    if (lineIndex >= ends.size())
        return false;

    std::size_t const byteOffset = static_cast<std::size_t>(listEndBit >> 3);
    if (byteOffset + 0x20 >= cline_.size())
        return false;
    CBitReader32 reader(cline_.data(), cline_.size(), byteOffset,
                        static_cast<std::size_t>(listEndBit & 7));

    // Decode per-line attributes (same layout as GetLineProperties).
    std::vector<std::uint32_t> flagsByLine;
    flagsByLine.reserve(ends.size());
    for (std::size_t i = 0; i < ends.size(); ++i) {
        std::uint32_t const code = info_.classTree.Decode(reader);
        std::uint32_t const roadClass = code & 0xfu;
        const std::uint32_t rawFlags = info_.splitClassAndFlags ? info_.flagsTree.Decode(reader) : code;
        std::uint32_t const flags = rawFlags >> 11;
        flagsByLine.push_back(flags);
        if (roadClass < 9 && info_.extraFieldEnabled)
            (void)reader.NextBits(3);
        std::uint32_t const nameRef = info_.nameRefTree.Decode(reader);
        if (nameRef == 0 && info_.nameRefEscapeBits > 0)
            (void)reader.NextBits(info_.nameRefEscapeBits);
        for (unsigned int s = 0; s < info_.speedCodeCount && s < 2; ++s) {
            std::uint32_t const speedCode = info_.speedTree.Decode(reader);
            if (s == 0 && speedCode == 0x100u)
                (void)info_.speedTree.Decode(reader);
        }
        if ((flags & 0x20u) != 0)
            return false;
        if ((flags & 0x1000u) != 0)
            return false;
        if (ends[i].targetId <= node.id) {
            (void)reader.NextBits(info_.nameIdWidth); // name id
            std::uint32_t const routePresent = reader.NextBits(1);
            if (routePresent != 0 && info_.routeNumberWidth > 0)
                (void)reader.NextBits(info_.routeNumberWidth);
        }
    }

    // Post-loop bit.
    (void)reader.NextBits(1);

    // Shape points.
    for (std::size_t i = 0; i < ends.size(); ++i) {
        if ((flagsByLine[i] & 0x40u) == 0)
            continue;
        if (ends[i].targetId > node.id)
            continue;
        if (info_.shapeCountTree.NodeCount() == 0
            || info_.shapeDeltaTree.NodeCount() == 0
            || info_.shapeDeltaWidth == 0) {
            return false;
        }
        std::uint32_t const pointCount = info_.shapeCountTree.Decode(reader);
        for (std::uint32_t p = 0; p < pointCount; ++p) {
            (void)reader.NextBits(1);
            std::uint32_t v = info_.shapeDeltaTree.Decode(reader);
            if (v == info_.deltaEscape)
                (void)reader.NextBits(info_.shapeDeltaWidth);
            (void)reader.NextBits(1);
            v = info_.shapeDeltaTree.Decode(reader);
            if (v == info_.deltaEscape)
                (void)reader.NextBits(info_.shapeDeltaWidth);
        }
    }

    // Lane guidance information.
    for (std::size_t i = 0; i < ends.size(); ++i) {
        if ((flagsByLine[i] & 0x2000u) == 0)
            continue;
        if (ends[i].targetId > node.id)
            continue;
        if (info_.laneSignTree.NodeCount() == 0
            || info_.lanePrimaryTree.NodeCount() == 0
            || info_.laneCountTree.NodeCount() == 0
            || info_.laneSecondaryTree.NodeCount() == 0
            || info_.laneArrowFlagsTree.NodeCount() == 0) {
            return false;
        }
        TLaneInformation lane;
        std::uint32_t const sign1 = info_.laneSignTree.Decode(reader);
        std::uint32_t const sign2 = info_.laneSignTree.Decode(reader);
        std::uint32_t count = info_.laneCountTree.Decode(reader);
        if (count > TLaneInformation::kMaxEntries)
            count = TLaneInformation::kMaxEntries;
        lane.entryCount = count;
        for (std::uint32_t e = 0; e < count; ++e) {
            TLaneInfoEntry& entry = lane.entries[e];
            entry.primaryId = static_cast<std::int32_t>(info_.lanePrimaryTree.Decode(reader)) - 1;
            if (e + 1 < count)
                entry.secondaryId = static_cast<std::int32_t>(info_.laneSecondaryTree.Decode(reader)) - 1;
            std::uint32_t const subCount = info_.laneCountTree.Decode(reader);
            entry.subEntryCount = static_cast<std::uint8_t>(
                std::min<std::uint32_t>(subCount, TLaneInfoEntry::kMaxSubEntries));
            for (std::uint32_t s = 0; s < entry.subEntryCount; ++s) {
                TLaneSubEntry& sub = entry.subEntries[s];
                sub.arrowTypeMask = info_.laneArrowFlagsTree.Decode(reader);
                sub.arrowCount = static_cast<std::uint8_t>(
                    std::min<std::uint32_t>(info_.laneCountTree.Decode(reader), TLaneSubEntry::kMaxArrows));
                sub.highlighted = reader.NextBits(1) != 0;
                for (std::uint8_t a = 0; a < sub.arrowCount; ++a) {
                    std::uint32_t arrow = reader.NextBits(2);
                    if (arrow == 3 && info_.laneArrowExtraBits > 0)
                        arrow = 3 + reader.NextBits(info_.laneArrowExtraBits);
                    sub.arrows[a] = static_cast<std::uint8_t>(arrow);
                }
            }
            entry.signPostId = static_cast<std::int16_t>(sign1) - 1;
            entry.signPostId2 = static_cast<std::int16_t>(sign2) - 1;
        }
        lane.valid = true;
        if (i == lineIndex) {
            out = lane;
            return true;
        }
    }

    out.valid = true;
    out.entryCount = 0;
    return true;
}

TLineFileInfo CLineFile::Locate(TBytes const& meta, CData const& data,
                                TBytes const& cline,
                                std::uint32_t version)
{
    TLineFileInfo info;
    if (!data.Valid() || meta.size() < 0x28 || cline.empty())
        return info;

    info.shift = data.Shift();
    info.mask = data.Mask();
    info.rawDeltaBits = LoadU32(meta, 0x24);
    info.deltaEscape = kDefaultDeltaEscape;
    if (info.shift == 0 || info.rawDeltaBits < 1 || info.rawDeltaBits > 32)
        return info;

    // CData::ReadHuffmanTrees reads one contiguous run of serialized trees
    // into CData fields. With all version flags enabled (v770/v810), the 1st
    // tree of the run is CData+0x39d0 (line count tree, GetUptoIDs) and the
    // 20th tree (index 19) is CData+0x3a18 (node delta tree, GetUptoIDs).
    std::vector<TCandidateTree> const trees = FindTrees(meta);
    if (trees.size() <= kDeltaTreeIndex + 3)
        return info;
    TCandidateTree const& countTree = trees[0];
    TCandidateTree const& deltaTree = trees[kDeltaTreeIndex];
    info.classTree = trees[1].tree;
    info.flagsTree = trees[2].tree;
    info.nameRefTree = trees[3].tree;
    if (trees.size() > 12)
        info.shapeDeltaTree = trees[12].tree;
    for (std::size_t i = 0; i < trees.size() && i < info.trees.size(); ++i)
        info.trees[i] = trees[i].tree;
    info.nameRefEscapeBits = LoadU32(meta, 0x0c);
    std::uint32_t const deltaMax =
        deltaTree.leaves.empty()
            ? 0 : *std::max_element(deltaTree.leaves.begin(), deltaTree.leaves.end());
    if (deltaTree.leafBits != 10 || deltaMax < info.deltaEscape)
        return info;
    info.countTree = countTree.tree;
    info.deltaTree = deltaTree.tree;
    info.countTreeOffset = countTree.offset;
    info.deltaTreeOffset = deltaTree.offset;

    // Sample nodes spread over the map to calibrate the average line bits per
    // page and the speed tree (when the .meta does not give them explicitly).
    std::vector<TNodeRec> sample;
    std::uint32_t const stride =
        std::max<std::uint32_t>(1, data.NodeCount() / 150);
    for (std::uint32_t id = 0; id < data.NodeCount(); id += stride) {
        TNodeRec node;
        if (data.GetNode(id, node))
            sample.push_back(node);
    }
    if (sample.empty())
        return TLineFileInfo{};

    auto scoreAvg = [&](std::uint32_t avg) -> long long {
        TLineFileInfo candidate = info;
        candidate.avgLineBitsPerPage = avg;
        candidate.valid = true;
        BuildPageTables(meta, data, avg, candidate);
        CLineFile const trial(cline, candidate);
        long long score = 0;
        for (TNodeRec const& node : sample) {
            std::vector<TLineEnd> ends;
            std::int64_t endBit = 0;
            if (!trial.GetUptoIDs(node, ends, &endBit)) {
                score -= 30;
                continue;
            }
            score += 10;
            if (node.id + 1 < data.NodeCount()) {
                TNodeRec following;
                if (data.GetNode(node.id + 1, following)) {
                    std::int64_t const gap =
                        trial.LineFileBitPosition(following) - endBit;
                    if (gap > 0 && gap < 1024)
                        score += 2;
                    else if (gap < 0)
                        score -= 6;
                }
            }
        }
        return score;
    };

    auto finish = [&](std::uint32_t avg) -> TLineFileInfo {
        // CData+0x3a44 (tree #26 of the block, DecodeLineSpeedData) is used
        // when the version flags enable it; otherwise calibrate which tree in
        // the block keeps line blocks contiguous.
        TLineFileInfo result = info;
        if (countTree.offset == 0xc178e) {
            result.speedTree = trees[26].tree;
            result.speedTreeOffset = trees[26].offset;
            result.speedCodeCount = 2;
            return FinishLocate(meta, data, cline, result, avg, version);
        }
        long long bestScore = std::numeric_limits<long long>::min();
        for (std::size_t index = 20;
             index < trees.size() && index <= 29; ++index) {
            if (trees[index].leaves.size() < 16)
                continue;
            for (unsigned int count : {2u}) {
                TLineFileInfo candidate = info;
                candidate.speedTree = trees[index].tree;
                candidate.speedTreeOffset = trees[index].offset;
                candidate.speedCodeCount = count;
                candidate.avgLineBitsPerPage = avg;
                candidate.valid = true;
                BuildPageTables(meta, data, avg, candidate);
                CLineFile const trial(cline, candidate);
                long long score = 0;
                for (TNodeRec const& node : sample) {
                    std::vector<TLineProperties> properties;
                    std::int64_t endBit = 0;
                    if (!trial.GetLineProperties(node, properties, &endBit)) {
                        score -= 30;
                        continue;
                    }
                    score += 10;
                    if (node.id + 1 < data.NodeCount()) {
                        TNodeRec following;
                        if (data.GetNode(node.id + 1, following)) {
                            std::int64_t const gap =
                                trial.LineFileBitPosition(following) - endBit;
                            if (gap > 0 && gap < 1024)
                                score += 2;
                            else if (gap < 0)
                                score -= 6;
                        }
                    }
                }
                if (score > bestScore) {
                    bestScore = score;
                    result = candidate;
                }
            }
        }
        return FinishLocate(meta, data, cline, result, avg, version);
    };

    std::uint64_t const impliedAvg =
        static_cast<std::uint64_t>(cline.size()) * 8 / data.PageCount();
    std::uint32_t const explicitAvg =
        data.DescriptorOffset() >= 4 ? LoadU32(meta, data.DescriptorOffset() - 4) : 0;
    if (explicitAvg >= impliedAvg / 2 && explicitAvg <= impliedAvg * 2) {
        // Newer maps store the average cline.dat bits per node page right
        // before the node descriptor table.
        return finish(explicitAvg);
    }
    std::vector<std::uint32_t> avgCandidates;
    for (double factor : {0.95, 1.0, 1.025, 1.05}) {
        std::uint32_t const value =
            static_cast<std::uint32_t>(impliedAvg * factor);
        if (value >= 1000 && value < 10000000)
            avgCandidates.push_back(value);
    }

    long long bestScore = std::numeric_limits<long long>::min();
    std::uint32_t bestAvg = 0;
    for (std::uint32_t avg : avgCandidates) {
        long long const score = scoreAvg(avg);
        if (score > bestScore) {
            bestScore = score;
            bestAvg = avg;
        }
    }
    return bestAvg ? finish(bestAvg) : TLineFileInfo{};
}
} // namespace nav2
