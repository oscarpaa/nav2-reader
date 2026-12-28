// CData.hpp - Nav2 map data reader (node layer).
//
// This covers the node path: the page descriptor table stored in the
// decrypted .meta and the compressed node records stored in cnode.dat.
// Name and line layers are implemented in CNameFile and CLineFile.
#pragma once

#include <cstddef>
#include <cstdint>

#include "nav2/TBytes.hpp"
#include "nav2/CQuadTree.hpp"

namespace nav2 {

/// Node record. Field names are unknown, so the byte offsets of the
/// original 0x18-byte structure are kept. field04 and field08 are map
/// coordinates; field0c is the line bit offset of the node inside its page.
struct TNodeRec {
    std::uint32_t id = 0;      ///< 0x00
    std::int32_t field04 = 0;  ///< 0x04
    std::int32_t field08 = 0;  ///< 0x08
    std::uint32_t field0c = 0; ///< 0x0c
    std::uint32_t field10 = 0; ///< 0x10
    std::uint32_t field14 = 0; ///< 0x14
};

/// Reader for one Nav2 map.
///
/// `meta` must be the decrypted .meta payload (see CMetaFile) and `cnode` the
/// contents of cnode.dat. The constructor locates the page descriptor table
/// and derives the page shift from the page and node counts stored in front
/// of it.
class CData {
public:
    CData(TBytes meta, TBytes cnode);

    /// True when the page descriptor table was found.
    bool Valid() const { return valid_; }

    std::uint32_t PageCount() const { return pageCount_; }
    std::uint32_t NodeCount() const { return nodeCount_; }
    unsigned int Shift() const { return shift_; }
    std::uint32_t Mask() const { return mask_; }
    std::size_t DescriptorOffset() const { return descriptorOffset_; }

    /// Decodes one node. Returns false for an out-of-range node or an invalid
    /// descriptor.
    bool GetNode(std::uint32_t nodeId, TNodeRec& out) const;

    /// Page descriptor as read from the .meta table (22 bytes per page).
    struct TPageDescriptor {
        std::uint32_t baseBit = 0;     ///< 0x04: first node bit offset in cnode.dat
        std::uint32_t residual = 0;    ///< 0x00: line bit offset residual
        std::int32_t lineBitOffset = 0;///< -(d4 & 0x7ffff)
        std::uint32_t bitsPerNode = 0;
        unsigned int widths[5] = {};   ///< bit widths of the five node fields
        std::int32_t field18 = 0;      ///< 0x08: added to the first decoded field
        std::uint32_t field1c = 0;     ///< 0x0c: added to the second decoded field
    };

    TPageDescriptor Descriptor(std::uint32_t page) const;

    TQuadInfo const& NodeQuadInfo() const { return nodeQuadInfo_; }
    TQuadInfo const& FaceQuadInfo() const { return faceQuadInfo_; }
    std::uint32_t NodeQuadBaseBit() const { return nodeQuadBaseBit_; }
    std::uint32_t FaceQuadBaseBit() const { return faceQuadBaseBit_; }
    int NodeQuadLevel() const { return nodeQuadLevel_; }
    int NodeQuadBitCount() const { return nodeQuadBitCount_; }
    TBytes const& CNodeData() const { return cnode_; }
    TBytes const& NodeQuadData() const { return nodeQuadData_.empty() ? cnode_ : nodeQuadData_; }
    TBytes const& FaceQuadData() const { return faceQuadData_; }

    static TQuadInfo ParseQuadInfo(TBytes const& data, std::size_t offset);
    void LoadNodeQuadInfo(TBytes const& data, std::size_t offset, std::uint32_t baseBit);
    void LoadFaceQuadInfo(TBytes const& data, std::size_t offset, std::uint32_t baseBit);
    bool LoadNodeQuadInfoFromBuffer(TBytes const& infoBuf, TBytes const& dataBuf);
    bool LoadFaceQuadInfoFromBuffer(TBytes const& buf, std::uint32_t expectedLevel0Count);
    bool LoadNodeQuadInfoFromReadMapInfo(TBytes const& mapInfoStream, TBytes const& nodeQuadStream);

private:
    void LocateDescriptorTable();

    TBytes meta_;
    TBytes cnode_;
    TBytes nodeQuadData_;
    TBytes faceQuadData_;
    TQuadInfo nodeQuadInfo_{};      // CData+0x356c (0x74 bytes)
    TQuadInfo faceQuadInfo_{};      // CData+0x35e4 (0x74 bytes)
    std::uint32_t nodeQuadBaseBit_ = 0;
    std::uint32_t faceQuadBaseBit_ = 0;
    int nodeQuadLevel_ = 0;
    int nodeQuadBitCount_ = 4;
    bool valid_ = false;
    std::size_t descriptorOffset_ = 0;
    std::uint32_t pageCount_ = 0;
    std::uint32_t nodeCount_ = 0;
    unsigned int shift_ = 0;
    std::uint32_t mask_ = 0;
};

} // namespace nav2
