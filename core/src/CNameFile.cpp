// CNameFile.cpp - Nav2 name file reader.
#include "nav2/CNameFile.hpp"

#include <algorithm>
#include <stdexcept>

namespace nav2 {

namespace {

std::uint16_t LoadU16(TBytes const& data, std::size_t offset)
{
    return U16Le(data.data() + offset);
}

std::uint32_t LoadU32(TBytes const& data, std::size_t offset)
{
    return U32Le(data.data() + offset);
}

std::int32_t LoadS32(TBytes const& data, std::size_t offset)
{
    return S32Le(data.data() + offset);
}

std::uint32_t ReadBit(TBytes const& data, std::size_t& bit)
{
    std::uint32_t const value =
        (data[bit >> 3] >> (bit & 7)) & 1u;
    ++bit;
    return value;
}

/// Leaves of a serialized Huffman tree, parsed iteratively so malformed blobs
/// cannot overflow the call stack.
struct TTreeScan {
    bool valid = false;
    std::vector<std::uint32_t> leaves;
};

TTreeScan ScanTree(THuffmanHeader const& header, std::size_t nodeBudget)
{
    TTreeScan scan;
    std::size_t bit = 0;
    std::size_t const capacity = header.blob.size() * 8;
    std::size_t pending = 1;
    std::size_t nodes = 0;

    while (pending > 0) {
        --pending;
        if (++nodes > nodeBudget || bit >= capacity)
            return scan;
        std::uint32_t const branch = ReadBit(header.blob, bit);
        if (branch == 0) {
            std::uint32_t symbol = 0;
            for (unsigned int i = 0; i < header.leafBits; ++i) {
                if (bit >= capacity)
                    return scan;
                symbol |= ReadBit(header.blob, bit) << i;
            }
            scan.leaves.push_back(header.symbolBase + symbol);
        } else {
            pending += 2;
        }
    }
    scan.valid = true;
    return scan;
}

/// Read a 9-byte tree header at `offset`; returns false when it is not a
/// plausible tree.
bool TryReadTreeHeader(TBytes const& meta, std::size_t offset,
                       THuffmanHeader& header)
{
    if (offset + 9 > meta.size())
        return false;
    try {
        header = ReadHuffmanHeader(meta.data() + offset, meta.size() - offset);
    } catch (std::runtime_error const&) {
        return false;
    }
    if (header.blobSize == 0 || header.symbolBase > 0x100000
        || header.leafBits == 0 || header.leafBits > 16)
        return false;
    return true;
}

/// Offset of the tree after the one at `offset`, without parsing its blob.
std::optional<std::size_t> NextTreeOffset(TBytes const& meta,
                                         std::size_t offset)
{
    THuffmanHeader header;
    if (!TryReadTreeHeader(meta, offset, header))
        return std::nullopt;
    std::size_t const next = offset + 9 + header.blobSize;
    if (next > meta.size())
        return std::nullopt;
    return next;
}

bool ReadTreeAt(TBytes const& meta, std::size_t offset, CHuffmanTree& out)
{
    THuffmanHeader header;
    if (!TryReadTreeHeader(meta, offset, header))
        return false;
    out = CHuffmanTree::FromBlob(header.blob, header.symbolBase, header.leafBits);
    return true;
}

int NameAlphabetScore(std::vector<std::uint32_t> const& leaves)
{
    int lowercase = 0;
    int uppercase = 0;
    int accents = 0;
    int digits = 0;
    bool space = false;
    for (std::uint32_t symbol : leaves) {
        if (symbol >= 'a' && symbol <= 'z')
            ++lowercase;
        else if (symbol >= 'A' && symbol <= 'Z')
            ++uppercase;
        else if (symbol >= '0' && symbol <= '9')
            ++digits;
        else if (symbol >= 0xA0 && symbol <= 0xFF)
            ++accents;
        else if (symbol == ' ')
            space = true;
    }
    if (lowercase < 20 || !space)
        return 0;
    return lowercase * 2 + uppercase + digits / 2 + accents / 4 + 4;
}

} // namespace

CNameFile::CNameFile(TBytes nameFile, TNameFileInfo info)
    : nameFile_(std::move(nameFile))
    , info_(std::move(info))
{
    valid_ = info_.bitsPerName > 0 && info_.bitsPerName <= 32
             && info_.pageShift > 0 && info_.pageShift < 31
             && !info_.pages.empty();
}

std::int32_t CNameFile::NameFileBitPosition(std::uint32_t nameId) const
{
    if (!valid_)
        return -1;

    // The index entry is read from cname.dat at bit offset bitsPerName * id.
    // The implementation reads a 16-byte window and fails when fewer bytes remain.
    std::uint64_t const indexBit =
        static_cast<std::uint64_t>(info_.bitsPerName) * nameId;
    std::size_t const indexByte = static_cast<std::size_t>(indexBit >> 3);
    if (indexByte + 0x10 > nameFile_.size())
        return -1;

    CBitReader32 indexReader(nameFile_.data(), nameFile_.size(), indexByte,
                             static_cast<std::size_t>(indexBit & 7));
    std::uint32_t const indexValue = indexReader.NextBits(info_.bitsPerName);

    std::uint32_t const page = nameId >> info_.pageShift;
    if (page >= info_.pages.size())
        return -1;

    TNamePage const& entry = info_.pages[page];
    std::uint32_t const slot = nameId & info_.IndexMask();
    std::uint64_t const scaled =
        (static_cast<std::uint64_t>(slot) * entry.size) >> info_.pageShift;

    // The implementation adds a signed base to unsigned terms; keep the wrap.
    std::uint32_t const position =
        static_cast<std::uint32_t>(entry.base)
        + static_cast<std::uint32_t>(scaled) + indexValue;
    return static_cast<std::int32_t>(position);
}

bool CNameFile::ReadNameData(std::uint32_t nameId, CBitReader32& reader,
                             unsigned int maxBytes) const
{
    std::int32_t const bitPosition = NameFileBitPosition(nameId);
    if (bitPosition == -1)
        return false;

    std::size_t const byteOffset =
        static_cast<std::size_t>(info_.dataBase)
        + (static_cast<std::uint32_t>(bitPosition) >> 3);
    if (byteOffset >= nameFile_.size())
        return false;

    std::size_t count = std::min<std::size_t>(maxBytes, kReadBufferSize);
    count = std::min<std::size_t>(count, nameFile_.size() - byteOffset);
    if (count == 0)
        return false;

    reader = CBitReader32(nameFile_.data(), nameFile_.size(), byteOffset,
                          static_cast<std::size_t>(bitPosition & 7));
    return true;
}

std::uint32_t CNameFile::DecodeNameId(CBitReader32& reader,
                                      std::uint32_t& lastId,
                                      bool newFormat) const
{
    std::uint32_t const mask =
        info_.nameIdBits >= 32 ? 0xffffffffu
                               : ((1u << info_.nameIdBits) - 1u);
    if (!newFormat) {
        // Version < 720: the id is stored directly, all ones means none.
        std::uint32_t const value = reader.NextBits(info_.nameIdBits);
        return value == mask ? 0xffffffffu : value;
    }

    // Version >= 720: a presence bit, then the id; absent ids reuse the cache.
    if (reader.NextBits(1) == 0)
        return lastId;
    std::uint32_t const value = reader.NextBits(info_.nameIdBits);
    lastId = value == mask ? 0xffffffffu : value;
    return lastId;
}

bool CNameFile::ReadName(std::uint32_t nameId, TNameTrees const& trees,
                         TBytes& out, std::size_t maxLength) const
{
    out.clear();
    std::uint32_t id = nameId;
    std::uint32_t previousType = 0;
    std::uint32_t delta = 0;

    // Bounded like the enclosing loop; a name is a handful of pieces.
    for (int piece = 0; piece < 64; ++piece) {
        CBitReader32 reader;
        if (!ReadNameData(id, reader, static_cast<unsigned int>(maxLength)))
            return false;

        std::uint32_t const type = trees.type.Decode(reader);
        if (type != 0)
            delta = trees.subType.Decode(reader);

        if (previousType == 0) {
            out = DecodeHuffmanTdes(reader, trees.name, nullptr, maxLength);
        } else {
            TBytes prefix =
                DecodeHuffmanSubstring(reader, trees.name, previousType, maxLength);
            prefix.insert(prefix.end(), out.begin(), out.end());
            out = prefix;
        }

        previousType = type;
        if (previousType == 0)
            return true;
        id -= delta;
    }
    return false;
}

bool CNameFile::GetNameIDList(std::uint32_t nameId,
                              CHuffmanTree const& typeTree,
                              CHuffmanTree const& languageTree,
                              std::vector<TNameID>& out) const
{
    out.clear();
    // The implementation also rejects ids below CData+0x2054 (a name-id lower
    // bound kept by the language object).
    if (nameId == 0xffffffffu || (nameId & 0xc0000000u) != 0)
        return false;

    unsigned int readSize = 0x80;
    for (int attempt = 0; attempt < 5; ++attempt) {
        CBitReader32 reader;
        if (!ReadNameData(nameId, reader, readSize))
            return false;

        std::size_t const start = reader.BitPosition();
        std::uint32_t const count = typeTree.Decode(reader);
        if (count < 1)
            return true;

        for (std::uint32_t i = 1;; ++i) {
            TNameID entry;
            entry.id = reader.NextBits(info_.nameIdBits);
            std::vector<std::uint32_t> const language =
                DecodeHuffmanString(reader, languageTree, nullptr, 16);
            if (!language.empty())
                entry.languageCode = language.front();

            // The implementation stops once the read window is exhausted and
            // retries with twice the size.
            if (readSize <= (reader.BitPosition() - start) >> 3)
                break;
            out.push_back(entry);
            if (i >= count)
                return true;
        }

        readSize = std::min<unsigned int>(readSize << 1,
                                          static_cast<unsigned int>(kReadBufferSize));
    }
    return false;
}

TNameFileInfo CNameFile::LocateInfo(TBytes const& meta, TBytes const& nameFile)
{
    TNameFileInfo info;
    if (nameFile.size() < 2)
        return info;

    // Page table first: it starts with -index[0] and the leading entries are
    // cumulative (base[p+1] = base[p] + size[p]).
    std::uint16_t const firstIndex = LoadU16(nameFile, 0);
    std::uint32_t const wanted = 0u - firstIndex;
    std::size_t tableOffset = 0;
    for (std::size_t offset = 4; offset + 8 <= meta.size(); ++offset) {
        if (LoadU32(meta, offset) != wanted)
            continue;
        std::uint32_t const pageCount = LoadU32(meta, offset - 4);
        if (pageCount == 0 || pageCount > 1000000)
            continue;
        if (offset + static_cast<std::size_t>(pageCount) * 8 > meta.size())
            continue;
        bool ok = true;
        std::int32_t base = static_cast<std::int32_t>(wanted);
        std::uint32_t previousSize = 0;
        std::uint32_t const verified = std::min<std::uint32_t>(pageCount, 16);
        for (std::uint32_t page = 0; page < pageCount; ++page) {
            std::int32_t const currentBase =
                LoadS32(meta, offset + static_cast<std::size_t>(page) * 8);
            std::uint32_t const currentSize =
                LoadU32(meta, offset + static_cast<std::size_t>(page) * 8 + 4);
            // A few shipped maps contain one garbage page entry in the middle
            // of the table, so only the leading entries are required to be
            // exactly cumulative.
            if (page > 0 && page < verified
                && currentBase
                       != static_cast<std::int32_t>(static_cast<std::uint32_t>(base)
                                                    + previousSize)) {
                ok = false;
                break;
            }
            base = currentBase;
            previousSize = currentSize;
        }
        if (!ok)
            continue;
        tableOffset = offset;
        info.pageCount = pageCount;
        break;
    }

    if (info.pageCount == 0)
        return info;

    info.pages.reserve(info.pageCount);
    for (std::uint32_t page = 0; page < info.pageCount; ++page) {
        TNamePage entry;
        entry.base = LoadS32(meta, tableOffset + static_cast<std::size_t>(page) * 8);
        entry.size = LoadU32(meta, tableOffset + static_cast<std::size_t>(page) * 8 + 4);
        info.pages.push_back(entry);
    }

    // Map header: 21 uint32 values with the index width and page shift at
    // entries 14 and 15. Keep the closest match before the page table.
    std::size_t headerOffset = 0;
    bool found = false;
    for (std::size_t offset = 0; offset + 21 * 4 <= tableOffset; ++offset) {
        std::uint32_t const values14 = LoadU32(meta, offset + 14 * 4);
        std::uint32_t const values15 = LoadU32(meta, offset + 15 * 4);
        if (values14 == 0 || values14 > 32 || values15 == 0 || values15 > 20)
            continue;
        bool small = true;
        for (std::size_t field = 0; field < 10; ++field) {
            if (LoadU32(meta, offset + field * 4) > 64)
                small = false;
        }
        for (std::size_t field = 13; field < 21; ++field) {
            if (LoadU32(meta, offset + field * 4) > 64)
                small = false;
        }
        if (!small || LoadU32(meta, offset + 12 * 4) < 1024)
            continue;
        headerOffset = offset;
        found = true;
    }
    if (found) {
        info.bitsPerName = LoadU32(meta, headerOffset + 14 * 4);
        info.pageShift = LoadU32(meta, headerOffset + 15 * 4);
        info.nameIdBits = LoadU32(meta, headerOffset + 16 * 4);
    }
    return info;
}

std::vector<std::size_t> CNameFile::FindNameTrees(TBytes const& meta)
{
    struct TCandidate {
        std::size_t offset = 0;
        int score = 0;
    };

    std::vector<TCandidate> candidates;
    for (std::size_t offset = 0; offset + 9 <= meta.size(); ++offset) {
        THuffmanHeader header;
        if (!TryReadTreeHeader(meta, offset, header))
            continue;
        if (header.nodeCount < 32 || header.nodeCount > 8192)
            continue;
        TTreeScan const scan = ScanTree(header, 1u << 15);
        if (!scan.valid || scan.leaves.size() > 2048)
            continue;
        int const score = NameAlphabetScore(scan.leaves);
        if (score == 0)
            continue;
        candidates.push_back({offset, score});
    }

    std::sort(candidates.begin(), candidates.end(),
              [](TCandidate const& a, TCandidate const& b) {
                  return a.score != b.score ? a.score > b.score : a.offset < b.offset;
              });

    std::vector<std::size_t> offsets;
    for (TCandidate const& candidate : candidates)
        offsets.push_back(candidate.offset);
    return offsets;
}

int CNameFile::DecodeScore(CNameFile const& file, TNameTrees const& trees)
{
    std::uint64_t const limit =
        static_cast<std::uint64_t>(file.Info().NamesPerPage())
        * file.Info().pageCount;
    if (limit == 0)
        return 0;

    int score = 0;
    for (std::uint32_t id = 0; id < limit && id < 8192; id += 16) {
        TBytes out;
        if (!file.ReadName(id, trees, out))
            continue;
        for (std::uint8_t byte : out) {
            if (byte == ' ')
                score += 4;
            else if ((byte >= 'a' && byte <= 'z') || (byte >= 'A' && byte <= 'Z')
                     || byte >= 0xA0)
                score += 1;
            else if (byte < 32 || (byte >= 127 && byte < 0xA0))
                score -= 4;
        }
    }
    return score;
}

TNameFileLayout CNameFile::Locate(TBytes const& meta, TBytes const& nameFile)
{
    TNameFileLayout layout;
    layout.info = LocateInfo(meta, nameFile);

    int bestScore = -1;
    for (std::size_t const treeOffset : FindNameTrees(meta)) {
        std::optional<std::uint32_t> const dataBase =
            LocateDataBase(meta, layout.info, treeOffset);
        if (!dataBase)
            continue;

        TNameTrees trees;
        if (!ReadTreeAt(meta, treeOffset, trees.name))
            continue;
        std::optional<std::size_t> position = NextTreeOffset(meta, treeOffset);
        if (!position || !NextTreeOffset(meta, *position))
            continue;
        position = NextTreeOffset(meta, *position);
        if (!position || !ReadTreeAt(meta, *position, trees.type))
            continue;
        position = NextTreeOffset(meta, *position);
        if (!position || !ReadTreeAt(meta, *position, trees.subType))
            continue;

        TNameFileInfo located = layout.info;
        located.dataBase = *dataBase;
        CNameFile const file(nameFile, located);

        int const score = DecodeScore(file, trees);
        if (score > bestScore) {
            bestScore = score;
            layout.nameTreeOffset = treeOffset;
            layout.dataBase = *dataBase;
            layout.trees = std::move(trees);
        }
    }
    return layout;
}

std::optional<std::uint32_t> CNameFile::LocateDataBase(TBytes const& meta,
                                                       TNameFileInfo const& info,
                                                       std::size_t nameTreeOffset)
{
    if (nameTreeOffset == 0 || info.pageCount == 0)
        return std::nullopt;

    // The tree sequence starts where the 14th (or 17th) tree is the name tree.
    for (unsigned int treeCount : {14u, 17u}) {
        for (std::size_t start = 16; start + 9 <= meta.size(); ++start) {
            std::size_t position = start;
            bool ok = true;
            for (unsigned int tree = 1; tree < treeCount; ++tree) {
                std::optional<std::size_t> const next = NextTreeOffset(meta, position);
                if (!next) {
                    ok = false;
                    break;
                }
                position = *next;
            }
            if (!ok || position != nameTreeOffset)
                continue;

            // Four uint32 fields precede the first tree; the first one is the
            // byte offset of the name data (CData+0x38f8).
            std::uint32_t const dataBase = LoadU32(meta, start - 16);
            if (dataBase >= info.IndexSizeUpperBound() && dataBase < 0x10000000u)
                return dataBase;
        }
    }
    return std::nullopt;
}

} // namespace nav2
