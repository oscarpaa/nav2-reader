// CFaceFile.cpp - reader for faces.dat.
#include "nav2/CFaceFile.hpp"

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

} // namespace

TFaceMetInfo CFaceFile::ParseMet(TBytes const& data)
{
    TFaceMetInfo info;
    if (data.size() < 0x10)
        return info;
    info.version = U32Le(data.data());
    info.flag = data[4];
    std::size_t pos = 5;
    while (pos < data.size() && data[pos] != 0) {
        unsigned char const c = data[pos];
        if (c >= 32 && c < 127)
            info.sourceName.push_back(static_cast<char>(c));
        else
            break;
        ++pos;
    }
    // Skip null terminator.
    if (pos < data.size() && data[pos] == 0)
        ++pos;
    if (pos + 8 > data.size())
        return info;
    info.field08 = static_cast<std::uint64_t>(U32Le(data.data() + pos))
        | (static_cast<std::uint64_t>(U32Le(data.data() + pos + 4)) << 32);
    pos += 8;
    if (pos + 12 > data.size())
        return info;
    info.field64c = U32Le(data.data() + pos);
    info.field650 = U32Le(data.data() + pos + 4);
    info.field594 = U32Le(data.data() + pos + 8);
    pos += 12;

    // Read the Huffman tree chain.
    std::size_t treePos = pos;
    // Some files may have alignment/padding; fall back to scan if needed.
    bool canRead = true;
    for (int t = 0; t < 3; ++t) {
        THuffmanHeader h;
        if (!TryReadTreeHeader(data, treePos, h)) { canRead = false; break; }
        treePos += 9 + h.blobSize;
    }
    if (!canRead) {
        bool found = false;
        for (std::size_t i = pos; i + 9 <= data.size(); ++i) {
            std::size_t j = i;
            bool ok = true;
            for (int t = 0; t < 3; ++t) {
                THuffmanHeader h;
                if (!TryReadTreeHeader(data, j, h)) { ok = false; break; }
                j += 9 + h.blobSize;
            }
            if (ok) { treePos = i; found = true; break; }
        }
        if (!found)
            return info;
    } else {
        treePos = pos;
    }

    for (int t = 0; t < 3 && treePos + 9 <= data.size(); ++t) {
        THuffmanHeader h;
        if (!TryReadTreeHeader(data, treePos, h))
            break;
        info.trees.push_back(CHuffmanTree::FromBlob(h.blob, h.symbolBase, h.leafBits));
        treePos += 9 + h.blobSize;
    }

    for (std::size_t i = treePos; i + 4 <= data.size(); i += 4)
        info.tailWords.push_back(U32Le(data.data() + i));

    if (info.tailWords.size() >= 9) {
        info.tail3910 = info.tailWords[0];
        info.tail3914 = info.tailWords[1];
        info.tail3918 = info.tailWords[2];
        info.tail391c = info.tailWords[3];
        info.tail788 = info.tailWords[4];
        info.tail78c = info.tailWords[5];
        info.tail790 = info.tailWords[6];
        info.tail794 = info.tailWords[7];
        info.tail3924 = info.tailWords[8];
    }

    info.valid = (info.trees.size() == 3);
    return info;
}

TFaceMetInfo CFaceFile::ParseMetFile(std::string const& path)
{
    return ParseMet(ReadFile(path));
}

CFaceFile CFaceFile::FromBuffer(TBytes const& data)
{
    CFaceFile file;
    if (data.size() < TFaceHeader::kSize)
        return file;

    std::size_t headerOffset = 0;
    // Layout A (0x3838 != 0): u32 count + count*u32 prefix table, then 0x74 header.
    // Layout B (0x3838 == 0): 0x74 header at offset 0.
    std::uint32_t const first = U32Le(data.data());
    bool const looksLikeHeaderAtZero = (first < 4096 && data.size() >= TFaceHeader::kSize);
    bool layoutA = false;
    if (looksLikeHeaderAtZero) {
        std::size_t const cand = 4 + static_cast<std::size_t>(first) * 4;
        if (cand + TFaceHeader::kSize <= data.size()) {
            std::uint32_t const h0 = U32Le(data.data() + cand);
            std::size_t const seekPos = cand + TFaceHeader::kSize + static_cast<std::size_t>(h0);
            if (seekPos + 4 <= data.size()) {
                layoutA = true;
                headerOffset = cand;
                file.prefixTable_.reserve(first);
                for (std::uint32_t i = 0; i < first; ++i)
                    file.prefixTable_.push_back(U32Le(data.data() + 4 + i * 4));
            }
        }
    }
    if (!layoutA) {
        headerOffset = 0;
    }

    if (headerOffset + TFaceHeader::kSize > data.size())
        return file;

    for (std::size_t i = 0; i < TFaceHeader::kWordCount; ++i)
        file.header_.words[i] = U32Le(data.data() + headerOffset + i * 4);
    file.version_ = file.header_.words[0];
    file.recordsStartOffset_ = static_cast<std::uint32_t>(headerOffset + TFaceHeader::kSize);
    file.dataOffset_ = file.recordsStartOffset_ + file.header_.words[0];

    std::size_t const indexPos = static_cast<std::size_t>(file.dataOffset_);
    if (indexPos + 4 <= data.size()) {
        file.indexCount_ = U32Le(data.data() + indexPos);
        std::size_t const count = file.indexCount_;
        std::size_t const need = indexPos + 4 + count * 8;
        if (need <= data.size() && count < 10000000) {
            file.indexA_.reserve(count);
            file.indexB_.reserve(count);
            for (std::size_t i = 0; i < count; ++i) {
                file.indexA_.push_back(U32Le(data.data() + indexPos + 4 + i * 8));
                file.indexB_.push_back(U32Le(data.data() + indexPos + 4 + i * 8 + 4));
            }
        }
    }

    std::size_t const wordsStart = headerOffset + TFaceHeader::kSize;
    std::size_t const wordCount = (data.size() - wordsStart) / 4;
    file.indexWords_.reserve(wordCount);
    for (std::size_t offset = wordsStart; offset + 4 <= data.size(); offset += 4)
        file.indexWords_.push_back(U32Le(data.data() + offset));

    file.valid_ = true;
    return file;
}

CFaceFile CFaceFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

std::vector<TFaceRec> CFaceFile::DecodeRecords(TBytes const& dat, TFaceMetInfo const& met,
                                               std::size_t byteOffset, std::size_t maxRecords)
{
    std::vector<TFaceRec> out;
    if (!met.valid || met.trees.size() < 3 || byteOffset >= dat.size())
        return out;

    std::uint32_t const bitsX = met.tail790;
    std::uint32_t const bitsY = met.tail794;
    std::int32_t const baseX = static_cast<std::int32_t>(met.tail788);
    std::int32_t const baseY = static_cast<std::int32_t>(met.tail78c);
    if (bitsX > 31 || bitsY > 31)
        return out;

    CHuffmanTree const& treeType = met.trees[1];  // 0x3a5c
    CHuffmanTree const& treeCount = met.trees[0]; // 0x3a58
    CHuffmanTree const& treePoint = met.trees[2]; // 0x3a60

    try {
        CBitReader32 reader(dat.data(), dat.size(), byteOffset, 0);
        for (std::size_t i = 0; i < maxRecords; ++i) {
            TFaceRec rec;
            rec.type = treeType.Decode(reader);
            rec.pointCount = treeCount.Decode(reader);
            if (rec.pointCount == 0 || rec.pointCount > 4096)
                break;

            std::int32_t px = baseX + static_cast<std::int32_t>(bitsX == 0 ? 0 : reader.NextBits(bitsX));
            std::int32_t py = baseY + static_cast<std::int32_t>(bitsY == 0 ? 0 : reader.NextBits(bitsY));
            rec.x = px;
            rec.y = py;
            rec.points.push_back({px, py});

            for (std::uint32_t p = 1; p < rec.pointCount && p < 4096; ++p) {
                std::uint32_t dxCode = treePoint.Decode(reader);
                if (dxCode == 0x400) {
                    dxCode = treePoint.Decode(reader);
                }
                std::int32_t dx = static_cast<std::int32_t>(dxCode);
                if (dxCode == 0x3ff) {
                    std::uint32_t const extraBits = met.tail3910 & 0xffu;
                    if (extraBits > 0 && extraBits <= 31)
                        dx = static_cast<std::int32_t>(reader.NextBits(extraBits));
                }
                const bool readSignX = (met.version <= 809u)
                    || (dx != 0 && rec.pointCount != 2);
                if (readSignX) {
                    if (reader.NextBits(1) != 0)
                        dx = -dx;
                }

                std::uint32_t dyCode = treePoint.Decode(reader);
                if (dyCode == 0x400) {
                    dyCode = treePoint.Decode(reader);
                }
                std::int32_t dy = static_cast<std::int32_t>(dyCode);
                if (dyCode == 0x3ff) {
                    std::uint32_t const extraBits = met.tail3910 & 0xffu;
                    if (extraBits > 0 && extraBits <= 31)
                        dy = static_cast<std::int32_t>(reader.NextBits(extraBits));
                }
                const bool readSignY = (met.version <= 809u)
                    || (dy != 0 && rec.pointCount != 2);
                if (readSignY) {
                    if (reader.NextBits(1) != 0)
                        dy = -dy;
                }

                px = px + dx;
                py = py + dy;
                rec.points.push_back({px, py});
            }

            out.push_back(rec);
        }
    } catch (std::exception const&) {
        // Best-effort decoding: return records decoded so far.
    }
    return out;
}

namespace {

static std::uint32_t BitsRequiredToStore(std::uint32_t value)
{
    std::uint32_t bits = 0;
    while (value != 0) {
        ++bits;
        value >>= 1;
    }
    return bits;
}

} // namespace

std::vector<TFaceRec> CFaceFile::DecodeAllFaces(TBytes const& dat, TFaceMetInfo const& met,
                                                std::vector<TFaceQuadBounds> const* quadBounds) const
{
    std::vector<TFaceRec> out;
    if (!valid_ || !met.valid || met.trees.size() < 3)
        return out;

    // Each quad entry holds faceType, quadOffset and quadSize (in bytes).
    // The quad's face records are packed consecutively up to quadSize bytes.
    std::uint32_t const bitsType = met.tail3914;
    std::uint32_t const bitsOff = met.tail3918;
    std::uint32_t const bitsSize = met.tail391c;
    std::uint32_t const entryBits = bitsType + bitsOff + bitsSize;
    std::uint32_t const shift = met.tail3924;
    if (bitsType == 0 || bitsOff == 0 || bitsSize == 0 || shift == 0 || shift >= 31)
        return out;
    if (met.tail790 > 31 || met.tail794 > 31)
        return out;
    if (indexCount_ == 0 || indexA_.size() < indexCount_ || indexB_.size() < indexCount_)
        return out;

    std::uint32_t const mask = (1u << shift) - 1u;
    std::uint32_t const maxQuads = indexCount_ << shift;
    std::int32_t const globalBaseX = static_cast<std::int32_t>(met.tail788);
    std::int32_t const globalBaseY = static_cast<std::int32_t>(met.tail78c);
    std::uint32_t const globalBitsX = met.tail790;
    std::uint32_t const globalBitsY = met.tail794;
    std::uint32_t const escBits = met.tail3910 & 0xffu;
    bool const useQuadBounds = (met.version > 809u) && quadBounds != nullptr;

    CHuffmanTree const& treeCount = met.trees[0];
    CHuffmanTree const& treeType = met.trees[1];
    CHuffmanTree const& treePoint = met.trees[2];

    for (std::uint32_t q = 0; q < maxQuads; ++q) {
        std::uint64_t const bitPos = static_cast<std::uint64_t>(q) * entryBits;
        std::size_t const bytePos =
            static_cast<std::size_t>(met.field650) + static_cast<std::size_t>(bitPos >> 3);
        if (bytePos + 8 > dat.size())
            break;

        CBitReader32 infoReader(dat.data(), dat.size(), bytePos,
                                static_cast<std::size_t>(bitPos & 7));
        (void)infoReader.NextBits(bitsType);
        std::uint32_t const quadOffset = infoReader.NextBits(bitsOff);
        std::uint32_t const quadSize = infoReader.NextBits(bitsSize);
        if (quadSize == 0)
            continue;

        std::uint32_t const page = q >> shift;
        if (page >= indexCount_)
            break;

        std::int64_t const fileOff =
            static_cast<std::int32_t>(indexA_[page])
            + static_cast<std::int64_t>(met.field64c)
            + static_cast<std::int64_t>(quadOffset)
            + ((static_cast<std::int64_t>(static_cast<std::int32_t>(indexB_[page]))
                * static_cast<std::int64_t>(q & mask)) >> shift);
        if (fileOff < 0 || static_cast<std::size_t>(fileOff) + quadSize > dat.size())
            continue;

        std::int32_t baseX = globalBaseX;
        std::int32_t baseY = globalBaseY;
        std::uint32_t bitsX = globalBitsX;
        std::uint32_t bitsY = globalBitsY;
        if (useQuadBounds) {
            if (q >= quadBounds->size())
                continue;
            TFaceQuadBounds const& qb = (*quadBounds)[q];
            if (!qb.valid)
                continue;
            baseX = qb.minX;
            baseY = qb.minY;
            bitsX = BitsRequiredToStore(static_cast<std::uint32_t>(qb.maxX - qb.minX));
            bitsY = BitsRequiredToStore(static_cast<std::uint32_t>(qb.maxY - qb.minY));
        }

        std::size_t const startByte = static_cast<std::size_t>(fileOff);
        std::int64_t const maxBits = static_cast<std::int64_t>(quadSize) * 8;
        // A face always encodes at least a type, a point count, an origin and
        // one delta pair; stop before the trailing padding bits of the quad.
        std::int64_t const kMinFaceBits = 16;

        try {
            CBitReader32 reader(dat.data(), dat.size(), startByte, 0);
            std::uint64_t const startBit = reader.BitPosition();
            while (static_cast<std::int64_t>(reader.BitPosition() - startBit) + kMinFaceBits <= maxBits) {
                TFaceRec rec;
                rec.type = treeType.Decode(reader);
                rec.pointCount = treeCount.Decode(reader);
                if (rec.pointCount < 2 || rec.pointCount > 4096)
                    break;

                std::int32_t px = baseX + static_cast<std::int32_t>(bitsX == 0 ? 0 : reader.NextBits(bitsX));
                std::int32_t py = baseY + static_cast<std::int32_t>(bitsY == 0 ? 0 : reader.NextBits(bitsY));
                rec.x = px;
                rec.y = py;
                rec.points.reserve(rec.pointCount == 2 ? 4 : rec.pointCount);
                rec.points.push_back({px, py});

                for (std::uint32_t p = 1; p < rec.pointCount; ++p) {
                    std::uint32_t dxCode = treePoint.Decode(reader);
                    if (dxCode == 0x400)
                        dxCode = treePoint.Decode(reader);
                    if (dxCode == 0x3ff && escBits > 0 && escBits <= 31)
                        dxCode = reader.NextBits(escBits);
                    std::int32_t dx = static_cast<std::int32_t>(dxCode);
                    const bool readSignX = (met.version <= 809u)
                        || (dx != 0 && rec.pointCount != 2);
                    if (readSignX) {
                        if (reader.NextBits(1) != 0)
                            dx = -dx;
                    }

                    std::uint32_t dyCode = treePoint.Decode(reader);
                    if (dyCode == 0x400)
                        dyCode = treePoint.Decode(reader);
                    if (dyCode == 0x3ff && escBits > 0 && escBits <= 31)
                        dyCode = reader.NextBits(escBits);
                    std::int32_t dy = static_cast<std::int32_t>(dyCode);
                    const bool readSignY = (met.version <= 809u)
                        || (dy != 0 && rec.pointCount != 2);
                    if (readSignY) {
                        if (reader.NextBits(1) != 0)
                            dy = -dy;
                    }

                    px += dx;
                    py += dy;
                    rec.points.push_back({px, py});
                }

                if (static_cast<std::int64_t>(reader.BitPosition() - startBit) > maxBits)
                    break;

                if (rec.pointCount == 2) {
                    std::int32_t const x0 = rec.points[0].first;
                    std::int32_t const y0 = rec.points[0].second;
                    std::int32_t const x1 = rec.points[1].first;
                    std::int32_t const y1 = rec.points[1].second;
                    rec.points = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
                    rec.pointCount = 4;
                }
                out.push_back(std::move(rec));
            }
        } catch (std::exception const&) {
            // Keep every face decoded before the truncated or padded tail.
        }
    }
    return out;
}

} // namespace nav2
