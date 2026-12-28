// CData.cpp - Nav2 map data reader (node layer).
#include "nav2/CData.hpp"

#include <algorithm>
#include <cstring>

#include "nav2/CBitReader32.hpp"

namespace nav2 {

namespace {

constexpr std::size_t kDescriptorSize = 22;

std::uint32_t LoadU32(TBytes const& data, std::size_t offset)
{
    return U32Le(data.data() + offset);
}

} // namespace

CData::CData(TBytes meta, TBytes cnode)
    : meta_(std::move(meta))
    , cnode_(std::move(cnode))
{
    LocateDescriptorTable();
}

void CData::LocateDescriptorTable()
{
    // The page descriptor table is 22-byte records. Page k+1 starts exactly
    // (nodes per page) * bitsPerNode(k) bits after page k, which gives a very
    // strong signature.  The page and node counts sit 8 or 12 bytes before
    // the table (the exact layout depends on the map version).
    std::size_t bestOffset = 0;
    std::uint32_t bestPages = 0;
    std::uint32_t bestNodes = 0;
    unsigned int bestShift = 0;

    for (std::size_t offset = 0; offset + kDescriptorSize * 8 <= meta_.size(); ++offset) {
        std::uint32_t bases[8] = {};
        std::uint32_t widths[8] = {};
        bool ok = true;
        for (unsigned int k = 0; k < 8 && ok; ++k) {
            std::size_t const position = offset + kDescriptorSize * k;
            std::uint32_t const d4 = LoadU32(meta_, position + 16);
            unsigned char const byte = meta_[position + 20];
            unsigned char const optional = meta_[position + 21];
            bases[k] = LoadU32(meta_, position + 4);
            widths[k] = ((d4 >> 0x13) & 0x1f) + ((d4 >> 0x18) & 0x1f)
                        + (byte & 0x1f) + ((d4 >> 0x18) >> 5)
                        + (optional == 0xff ? 1u : 0u);
            if (widths[k] == 0 || widths[k] > 63)
                ok = false;
        }
        if (!ok)
            continue;

        std::uint32_t perPage = 0;
        for (unsigned int k = 0; k < 7 && ok; ++k) {
            std::uint32_t const delta = bases[k + 1] - bases[k];
            if (delta % widths[k] != 0) {
                ok = false;
                break;
            }
            std::uint32_t const ratio = delta / widths[k];
            if (k == 0)
                perPage = ratio;
            else if (ratio != perPage)
                ok = false;
        }
        if (!ok || perPage < 2 || (perPage & (perPage - 1)) != 0)
            continue;

        unsigned int shift = 0;
        while ((1u << shift) < perPage)
            ++shift;

        for (std::size_t back : {std::size_t(8), std::size_t(0xc)}) {
            if (offset < back)
                continue;
            std::uint32_t const pages = LoadU32(meta_, offset - back);
            std::uint32_t const nodes = LoadU32(meta_, offset - back + 4);
            if (pages == 0 || pages > 1000000 || nodes < pages || nodes > 100000000)
                continue;
            std::uint32_t const lastPage = nodes >> shift;
            if (lastPage + 1 < pages || lastPage > pages)
                continue;
            if (static_cast<std::uint64_t>(offset)
                    + static_cast<std::uint64_t>(kDescriptorSize) * pages
                > meta_.size())
                continue;
            if (pages > bestPages) {
                bestOffset = offset;
                bestPages = pages;
                bestNodes = nodes;
                bestShift = shift;
            }
            break;
        }
    }

    if (bestPages == 0)
        return;

    std::uint32_t validNodes = bestNodes;
    std::uint64_t const maxBit = static_cast<std::uint64_t>(cnode_.size()) * 8;
    std::uint32_t prevBase = 0;
    for (std::uint32_t page = 0; page < bestPages; ++page) {
        std::size_t const pos = bestOffset + kDescriptorSize * page;
        std::uint32_t const baseBit = LoadU32(meta_, pos + 4);
        if (baseBit < prevBase || static_cast<std::uint64_t>(baseBit) > maxBit) {
            validNodes = std::min(bestNodes, page << bestShift);
            break;
        }
        prevBase = baseBit;
    }

    descriptorOffset_ = bestOffset;
    pageCount_ = bestPages;
    nodeCount_ = validNodes;
    shift_ = bestShift;
    mask_ = (1u << bestShift) - 1;
    valid_ = true;

    // Load real node quad info block (CData+0x356c) from available buffers.
    if (!LoadNodeQuadInfoFromBuffer(meta_, cnode_))
        LoadNodeQuadInfoFromBuffer(cnode_, cnode_);
}

CData::TPageDescriptor CData::Descriptor(std::uint32_t page) const
{
    TPageDescriptor descriptor;
    if (!valid_ || page >= pageCount_)
        return descriptor;

    std::size_t const position = descriptorOffset_ + kDescriptorSize * page;
    if (position + kDescriptorSize > meta_.size())
        return descriptor;

    std::uint32_t const d4 = LoadU32(meta_, position + 16);
    unsigned char const byte = meta_[position + 20];
    unsigned char const optional = meta_[position + 21];

    descriptor.residual = LoadU32(meta_, position);
    descriptor.baseBit = LoadU32(meta_, position + 4);
    descriptor.lineBitOffset =
        -static_cast<std::int32_t>(LoadU32(meta_, position + 16) & 0x7ffffu);
    descriptor.field18 = static_cast<std::int32_t>(LoadU32(meta_, position + 8));
    descriptor.field1c = LoadU32(meta_, position + 12);
    descriptor.widths[0] = (d4 >> 0x13) & 0x1f;
    descriptor.widths[1] = (d4 >> 0x18) & 0x1f;
    descriptor.widths[2] = byte & 0x1f;
    descriptor.widths[3] = (d4 >> 0x18) >> 5;
    descriptor.widths[4] = optional == 0xff ? 1u : 0u;
    for (unsigned int width : descriptor.widths)
        descriptor.bitsPerNode += width;
    return descriptor;
}

bool CData::GetNode(std::uint32_t nodeId, TNodeRec& out) const
{
    if (!valid_ || nodeId >= nodeCount_)
        return false;

    std::uint32_t const page = nodeId >> shift_;
    std::uint32_t const index = nodeId & mask_;
    TPageDescriptor const descriptor = Descriptor(page);
    if (descriptor.bitsPerNode == 0)
        return false;

    std::uint64_t const bitPosition =
        static_cast<std::uint64_t>(descriptor.baseBit)
        + static_cast<std::uint64_t>(index) * descriptor.bitsPerNode;
    std::size_t const byteOffset = static_cast<std::size_t>(bitPosition >> 3);
    if (byteOffset >= cnode_.size())
        return false;

    CBitReader32 reader(cnode_.data(), cnode_.size(),
                        static_cast<std::size_t>(bitPosition >> 3),
                        static_cast<std::size_t>(bitPosition & 7));

    std::uint32_t fields[5] = {};
    for (unsigned int i = 0; i < 5; ++i)
        fields[i] = reader.NextBits(descriptor.widths[i]);

    out = TNodeRec{};
    out.id = nodeId;
    out.field04 = static_cast<std::int32_t>(fields[0]) + descriptor.field18;
    out.field08 = static_cast<std::int32_t>(fields[1])
                  + static_cast<std::int32_t>(descriptor.field1c);
    out.field0c = fields[2];
    out.field10 = fields[3];
    out.field14 = fields[4];
    return true;
}

TQuadInfo CData::ParseQuadInfo(TBytes const& data, std::size_t offset)
{
    TQuadInfo q{};
    if (offset + 0x74 > data.size())
        return q;
    auto u32 = [&](std::size_t o) -> std::uint32_t {
        return LoadU32(data, offset + o);
    };
    auto i32 = [&](std::size_t o) -> std::int32_t {
        return static_cast<std::int32_t>(LoadU32(data, offset + o));
    };
    q.field00 = u32(0x00);
    for (int i = 0; i < 6; ++i)
        q.levelStart[i] = u32(0x04 + static_cast<std::size_t>(i) * 4);
    for (int i = 0; i < 6; ++i)
        q.levelCount[i] = u32(0x1c + static_cast<std::size_t>(i) * 4);
    q.field34 = u32(0x34);
    q.rectLeft = i32(0x38);
    q.rectTop = i32(0x3c);
    q.rectRight = i32(0x40);
    q.rectBottom = i32(0x44);
    q.baseNodeCount = u32(0x48);
    q.baseSortPos = u32(0x4c);
    q.manyBitsB0 = u32(0x50);
    q.manyBitsB1 = u32(0x54);
    q.manyBitsA0 = u32(0x58);
    q.manyBitsA1 = u32(0x5c);
    q.bitsPerRecord = u32(0x60);
    q.field64 = u32(0x64);
    q.field68 = u32(0x68);
    q.field6c = u32(0x6c);
    q.field70 = u32(0x70);
    return q;
}

void CData::LoadNodeQuadInfo(TBytes const& data, std::size_t offset, std::uint32_t baseBit)
{
    nodeQuadInfo_ = ParseQuadInfo(data, offset);
    nodeQuadBaseBit_ = baseBit;
}

void CData::LoadFaceQuadInfo(TBytes const& data, std::size_t offset, std::uint32_t baseBit)
{
    faceQuadInfo_ = ParseQuadInfo(data, offset);
    faceQuadBaseBit_ = baseBit;
}

bool CData::LoadNodeQuadInfoFromBuffer(TBytes const& infoBuf, TBytes const& dataBuf)
{
    if (pageCount_ == 0)
        return false;
    const std::size_t scanLimit = infoBuf.size();
    for (std::size_t off = 0; off + 0x78 <= scanLimit; off += 4) {
        TQuadInfo q = ParseQuadInfo(infoBuf, off);
        if (q.bitsPerRecord < 16 || q.bitsPerRecord > 200)
            continue;
        if (q.rectLeft >= q.rectRight || q.rectTop == q.rectBottom)
            continue;
        bool hasLevels = false;
        for (int i = 0; i < 6; ++i) {
            if (q.levelCount[i] != 0) { hasLevels = true; break; }
        }
        if (!hasLevels)
            continue;
        bool badLevels = false;
        for (int i = 0; i < 6; ++i) {
            if (q.levelCount[i] > nodeCount_) { badLevels = true; break; }
        }
        if (badLevels)
            continue;

        // Base bit is the file position after the 0x74-byte info block.
        std::uint32_t const baseBit = static_cast<std::uint32_t>(off + 0x74);
        if (baseBit >= dataBuf.size())
            continue;

        // Try levels as the original does (level varies). Accept if any yields valid quads.
        bool ok = false;
        int foundLevel = 0;
        int foundBitCount = 4;
        for (int bitCountTry : {4, 0}) {
            for (int level = 0; level < 6 && !ok; ++level) {
                if (q.levelCount[level] == 0)
                    continue;
                CQuadTree t;
                if (t.Construct(&q, &dataBuf, baseBit, level, bitCountTry) != 0)
                    continue;
                t.FindStart(q.rectLeft, q.rectTop, q.rectRight, q.rectBottom);
                TQuadRecord rec;
                int good = 0;
                for (int i = 0; i < 8 && t.FindNext(rec, 0); ++i) {
                    if (rec.nodeCount == 0)
                        continue;
                    std::uint64_t const endNode = static_cast<std::uint64_t>(rec.nodeStart) + rec.nodeCount;
                    if (endNode > nodeCount_ + 4096u)
                        continue;
                    ++good;
                }
                if (good > 0) {
                    ok = true;
                    foundLevel = level;
                    foundBitCount = bitCountTry;
                }
            }
        }
        if (!ok)
            continue;

        nodeQuadInfo_ = q;
        nodeQuadBaseBit_ = baseBit;
        nodeQuadLevel_ = foundLevel;
        nodeQuadBitCount_ = foundBitCount;
        nodeQuadData_ = dataBuf;
        return true;
    }
    return false;
}

bool CData::LoadNodeQuadInfoFromReadMapInfo(TBytes const& mapInfoStream, TBytes const& nodeQuadStream)
{
    // Sequential read following CData::ReadMapInfo.
    // ReadMapInfo reads the map header from the main stream (mapinfo.dat, magic "STREET")
    // and reads the node quad info (CData+0x356c, 0x74 bytes) from pCStack_49c.
    // For version > 699 pCStack_49c is the split stream (tables.dat).

    auto readU32 = [](TBytes const& buf, std::size_t pos, std::uint32_t& out) -> bool {
        if (pos + 4 > buf.size())
            return false;
        out = LoadU32(buf, pos);
        return true;
    };

    std::size_t mapPos = 0;
    if (mapInfoStream.size() < 10)
        return false;

    // 6-byte magic + 4-byte version (ReadMapInfo: Read 6, ReadLittle2Host version).
    static constexpr unsigned char kMagic[6] = {'S', 'T', 'R', 'E', 'E', 'T'};
    if (std::memcmp(mapInfoStream.data(), kMagic, 6) != 0)
        return false;
    mapPos += 6;

    std::uint32_t version = 0;
    if (!readU32(mapInfoStream, mapPos, version))
        return false;
    mapPos += 4;

    // Version range check (original: version - 200U <= 610).
    if (version - 200u > 610u)
        return false;

    const bool split = (version > 699u);

    // For version > 499: read flags (4 bytes) from the main stream.
    std::uint32_t flags = 0;
    bool hasFlags = false;
    if (version > 499u) {
        if (!readU32(mapInfoStream, mapPos, flags))
            return false;
        mapPos += 4;
        hasFlags = true;

        const std::uint32_t flagByte0 = flags & 0xffu;
        // Original guard: flagByte0 < 0xb and bit set in 1278 (0x4FE).
        if (flagByte0 >= 11u)
            return false;
        const std::uint32_t mask = 1278u;
        if (((1u << flagByte0) & mask) == 0u)
            return false;

        // Flag parsing consumes no extra stream bytes except the optional block below.
        const std::uint32_t upperFlags = flags >> 8;
        (void)upperFlags;

        // Original: if ((flags & 0x800000) != 0 && version > 699) read 16 bytes + 4 bytes.
        if (((flags & 0x800000u) != 0u) && split) {
            // 16 single-byte reads + 1 u32 read from main stream.
            if (mapPos + 16 + 4 > mapInfoStream.size())
                return false;
            mapPos += 16;
            mapPos += 4;
        }
    } else {
        // version <= 499: no flags read, falls through to LAB_00862f04.
        (void)hasFlags;
    }

    // LAB_00862f04: derived flags only, no stream reads.
    // Next read in sequence: CGameFileCache_Read(pCStack_49c, this+0x356c, 0x74, 0)
    // For split (version > 699) pCStack_49c is the tables stream, cursor starts at 0.
    // For non-split pCStack_49c is the main stream, cursor continues at mapPos.
    TBytes const& quadStream = split ? nodeQuadStream : mapInfoStream;
    std::size_t quadPos = split ? 0u : mapPos;

    if (quadPos + 0x74 > quadStream.size())
        return false;

    TQuadInfo q = ParseQuadInfo(quadStream, quadPos);
    if (q.bitsPerRecord < 16 || q.bitsPerRecord > 200)
        return false;
    bool hasLevels = false;
    for (int i = 0; i < 6; ++i) {
        if (q.levelCount[i] != 0) {
            hasLevels = true;
            break;
        }
    }
    if (!hasLevels)
        return false;

    // baseBit is the file cursor after reading 0x74 bytes (byte offset).
    std::uint32_t const baseBit = static_cast<std::uint32_t>(quadPos + 0x74);

    // Original then seeks forward by field00 on the same stream.
    // The quad bitstream data is addressed by baseBit (byte base) in that stream.
    // Accept the block if it can produce valid quads for node ranges.
    bool ok = false;
    int foundLevel = 0;
    int foundBitCount = 4;
    for (int bitCountTry : {4, 0}) {
        for (int level = 0; level < 6 && !ok; ++level) {
            if (q.levelCount[level] == 0)
                continue;
            CQuadTree t;
            if (t.Construct(&q, &quadStream, baseBit, level, bitCountTry) != 0)
                continue;
            t.FindStart(q.rectLeft, q.rectTop, q.rectRight, q.rectBottom);
            TQuadRecord rec;
            int good = 0;
            for (int i = 0; i < 8 && t.FindNext(rec, 0); ++i) {
                if (rec.nodeCount == 0)
                    continue;
                std::uint64_t const endNode = static_cast<std::uint64_t>(rec.nodeStart) + rec.nodeCount;
                if (endNode > nodeCount_ + 4096u)
                    continue;
                ++good;
            }
            if (good > 0) {
                ok = true;
                foundLevel = level;
                foundBitCount = bitCountTry;
            }
        }
    }
    if (!ok)
        return false;

    nodeQuadInfo_ = q;
    nodeQuadBaseBit_ = baseBit;
    nodeQuadLevel_ = foundLevel;
    nodeQuadBitCount_ = foundBitCount;
    nodeQuadData_ = quadStream;
    return true;
}

bool CData::LoadFaceQuadInfoFromBuffer(TBytes const& buf, std::uint32_t /*expectedLevel0Count*/)
{
    // ReadFaceInfo reads the 0x74-byte face quad info at offset 0 of the faces stream.
    if (buf.size() < 0x78)
        return false;
    TQuadInfo q = ParseQuadInfo(buf, 0);
    if (q.bitsPerRecord < 16 || q.bitsPerRecord > 400)
        return false;
    if (q.rectLeft >= q.rectRight)
        return false;
    bool hasLevels = false;
    for (int i = 0; i < 6; ++i) {
        if (q.levelCount[i] != 0)
            hasLevels = true;
    }
    if (!hasLevels)
        return false;

    std::uint32_t const baseBit = 0x74; // byte position after the 0x74-byte info block
    CQuadTree t;
    if (t.Construct(&q, &buf, baseBit, 0, 0) != 0)
        return false;
    t.FindStart(q.rectLeft, q.rectTop, q.rectRight, q.rectBottom);
    TQuadRecord rec;
    if (!t.FindNext(rec, 1))
        return false;
    faceQuadInfo_ = q;
    faceQuadBaseBit_ = baseBit;
    faceQuadData_ = buf;
    return true;
}

} // namespace nav2
