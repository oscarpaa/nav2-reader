// CNameFile.hpp - Nav2 name file reader (cname.dat and its page tables).
//
// The name file is split in two parts: cname.dat holds a bit-packed index
// followed by the Huffman coded name data, and the decrypted .meta holds
// the per-page base/size table plus the Huffman trees used to expand the
// names.
//
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "nav2/CBitReader32.hpp"
#include "nav2/CHuffman.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

/// One entry of the per-page table stored at CData+0x37c0 (base) and
/// CData+0x37c4 (size). The base is signed: the first entry is -index[0] so
/// that name 0 starts at bit 0 of the data region, and every following base is
/// the previous base plus the previous size.
struct TNamePage {
    std::int32_t base = 0;
    std::uint32_t size = 0;
};

/// Name-file parameters. The CData field offsets are kept because the map
/// header field names are not known.
struct TNameFileInfo {
    std::uint32_t bitsPerName = 0; ///< CData+0x3694: width of one index entry
    unsigned int pageShift = 0;    ///< CData+0x3698: names per page = 1 << shift
    std::uint32_t nameIdBits = 0;  ///< CData+0x369c: width of a name id
    std::uint32_t pageCount = 0;   ///< CData+0x37bc
    std::uint32_t dataBase = 0;    ///< CData+0x38f8: byte offset of name data
    std::vector<TNamePage> pages;

    std::uint32_t NamesPerPage() const { return 1u << pageShift; }
    std::uint32_t IndexMask() const { return NamesPerPage() - 1; }

    /// Upper bound of the index array in bytes (all pages full).
    std::uint64_t IndexSizeUpperBound() const
    {
        return static_cast<std::uint64_t>(bitsPerName) * NamesPerPage()
               * pageCount / 8;
    }
};

/// The three Huffman trees used to read a name. Offsets in the .meta:
/// name at CData+0x3a04, type at CData+0x3a10, substring type at CData+0x3a14.
struct TNameTrees {
    CHuffmanTree name;
    CHuffmanTree type;
    CHuffmanTree subType;
};

/// Result of locating the name layer in a map: the page-table parameters, the
/// Huffman trees used for the name strings and the byte offset of name data.
struct TNameFileLayout {
    TNameFileInfo info;
    TNameTrees trees;
    std::size_t nameTreeOffset = 0; ///< byte offset of the tree header in the .meta
    std::uint32_t dataBase = 0;     ///< CData+0x38f8

    bool Valid() const
    {
        return info.pageCount != 0 && nameTreeOffset != 0 && dataBase != 0;
    }
};

/// One entry produced by GetNameIDList: a name id plus the language code that
/// was stored next to it (only its first symbol is kept).
struct TNameID {
    std::uint32_t id = 0xffffffff;
    std::uint32_t languageCode = 0;
};

/// Reader for the name layer of one Nav2 map.
///
/// `nameFile` is the contents of cname.dat and `info` the parameters located
/// in the .meta (see Locate). The class only needs those two inputs: the
/// Huffman trees are passed to the decoding calls, mirroring the CData
/// CData tree pointers.
class CNameFile {
public:
    /// CData::ReadNameData clamps the read to 0x401 bytes (CData buffer).
    static constexpr std::size_t kReadBufferSize = 0x401;
    /// Tdes capacity used by CData::ReadName.
    static constexpr std::size_t kMaxNameLength = 0x100;

    CNameFile() = default;
    CNameFile(TBytes nameFile, TNameFileInfo info);

    bool Valid() const { return valid_; }

    TBytes const& Data() const { return nameFile_; }
    TNameFileInfo const& Info() const { return info_; }

    /// CData::NameFileBitPosition(int) @ 0x838560.
    ///
    /// Reads `bitsPerName` bits at bit offset `bitsPerName * nameId` from the
    /// index at the start of cname.dat, then adds the page base, the scaled
    /// page offset and the index value. Returns -1 when the id is out of
    /// range or the index cannot be read.
    std::int32_t NameFileBitPosition(std::uint32_t nameId) const;

    /// CData::ReadNameData(unsigned int, TBitReader32&, unsigned int)
    /// @ 0x8a7e04. Positions `reader` on the name bytes; at most
    /// `maxBytes` (clamped to kReadBufferSize) are exposed.
    bool ReadNameData(std::uint32_t nameId, CBitReader32& reader,
                      unsigned int maxBytes = kReadBufferSize) const;

    /// CData::DecodeNameId(TBitReader32&) @ 0x836eec.
    ///
    /// `newFormat` selects the version >= 720 branch (a presence
    /// bit followed by the id, with a cache in `lastId`). Returns 0xffffffff
    /// when the encoded id is all ones / absent.
    std::uint32_t DecodeNameId(CBitReader32& reader, std::uint32_t& lastId,
                               bool newFormat) const;

    /// CData::ReadName(unsigned int, Tdes&, int, CTranslationCode*)
    /// @ 0x8a892c.
    ///
    /// A name is composed of several pieces: a full Huffman string followed by
    /// substrings that are prepended while the type code read from the type
    /// tree is non-zero. The substring length is the previous type code and
    /// the read position moves by the code from the substring type tree.
    bool ReadName(std::uint32_t nameId, TNameTrees const& trees,
                  TBytes& out, std::size_t maxLength = kMaxNameLength) const;

    /// CData::GetNameIDList(unsigned int, CSimpleArray<TNameID>&) @ 0x8a8ce4.
    ///
    /// Reads the entry count from `typeTree`, then one id and one language
    /// code per entry. Retries with a larger read window (up to
    /// kReadBufferSize) like the five attempts.
    bool GetNameIDList(std::uint32_t nameId, CHuffmanTree const& typeTree,
                       CHuffmanTree const& languageTree,
                       std::vector<TNameID>& out) const;

    /// Locate the whole name layer in the .meta and cname.dat.
    ///
    /// The header is the run of 21 uint32 values whose entries 14 and 15 are
    /// the index width and the page shift (1..32 / 1..20) and whose first ten
    /// and last eight entries are small field widths. The page table is the
    /// run of (int32 base, uint32 size) pairs that starts with -index[0] (so
    /// name 0 maps to bit 0) and is cumulative; the page count is the uint32
    /// right before it. The name tree and the data base are then chosen by
    /// decoding a sample of names and keeping the combination that produces
    /// the most readable text.
    static TNameFileLayout Locate(TBytes const& meta, TBytes const& nameFile);

    /// Header and page table only (no tree, no data base). Exposed for tests
    /// and for callers that already know the trees.
    static TNameFileInfo LocateInfo(TBytes const& meta, TBytes const& nameFile);

    /// Derive CData+0x38f8 (the byte offset of the name data) from the .meta.
    ///
    /// The first Huffman tree of the name section is preceded by four uint32
    /// fields, the first being the data base. The tree sequence start T is the
    /// offset where the 14th (or 17th) tree is `nameTreeOffset`; dataBase is
    /// then U32(meta, T - 16). Returns nothing when the value is not plausible.
    static std::optional<std::uint32_t> LocateDataBase(TBytes const& meta,
                                                      TNameFileInfo const& info,
                                                      std::size_t nameTreeOffset);

private:
    static std::vector<std::size_t> FindNameTrees(TBytes const& meta);
    static int DecodeScore(CNameFile const& file, TNameTrees const& trees);

    TBytes nameFile_;
    TNameFileInfo info_;
    bool valid_ = false;
};

} // namespace nav2
