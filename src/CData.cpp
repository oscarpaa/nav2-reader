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

            std::uint64_t const maxBit =
                static_cast<std::uint64_t>(cnode_.size()) * 8;
            std::uint32_t prevBase = 0;
            bool sane = true;
            std::uint32_t validPages = 0;
            for (std::uint32_t p = 0; p < pages && sane; ++p) {
                std::size_t const pos = offset + kDescriptorSize * p;
                std::uint32_t const baseBit = LoadU32(meta_, pos + 4);
                if (baseBit < prevBase || static_cast<std::uint64_t>(baseBit) > maxBit) {
                    sane = false;
                    break;
                }
                prevBase = baseBit;
                ++validPages;
            }
            if (validPages == 0)
                continue;
            std::uint32_t const candidatePages = sane ? pages : validPages;
            std::uint32_t const candidateNodes =
                std::min(nodes, candidatePages << shift);
            if (candidatePages > bestPages) {
                bestOffset = offset;
                bestPages = candidatePages;
                bestNodes = candidateNodes;
                bestShift = shift;
            }
            break;
        }
    }

    if (bestPages == 0)
        return;

    descriptorOffset_ = bestOffset;
    pageCount_ = bestPages;
    nodeCount_ = bestNodes;
    shift_ = bestShift;
    mask_ = (1u << bestShift) - 1;
    valid_ = true;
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

} // namespace nav2
