#include "nav2/CAreaResolver.hpp"

#include <algorithm>

namespace nav2 {

void CAreaResolver::Init(TQuadInfo const* nodeQuadInfo, TBytes const* nodeQuadData,
                         std::uint32_t nodeQuadBaseBit, int nodeLevel, int nodeBitCount,
                         TQuadInfo const* faceQuadInfo, TBytes const* faceQuadData,
                         std::uint32_t faceQuadBaseBit, int faceLevel, int faceBitCount)
{
    nodeQuadInfo_ = nodeQuadInfo;
    nodeQuadData_ = nodeQuadData;
    nodeQuadBaseBit_ = nodeQuadBaseBit;
    nodeLevel_ = nodeLevel;
    nodeBitCount_ = nodeBitCount;
    faceQuadInfo_ = faceQuadInfo;
    faceQuadData_ = faceQuadData;
    faceQuadBaseBit_ = faceQuadBaseBit;
    faceLevel_ = faceLevel;
    faceBitCount_ = faceBitCount;
    Reset();
}

void CAreaResolver::Reset()
{
    quads_.clear();
    quadIndex_ = 0;
    active_ = false;
}

void CAreaResolver::BuildNodeQuads(std::int32_t left, std::int32_t top,
                                   std::int32_t right, std::int32_t bottom, int mode)
{
    nodeTree_.Reset();
    if (!nodeQuadInfo_ || !nodeQuadData_)
        return;
    if (nodeTree_.Construct(nodeQuadInfo_, nodeQuadData_, nodeQuadBaseBit_, nodeLevel_, nodeBitCount_) != 0)
        return;
    nodeTree_.FindStart(left, top, right, bottom);

    TQuadRecord rec;
    while (nodeTree_.FindNext(rec, mode)) {
        TQuadEntry e;
        e.left = rec.left;
        e.top = rec.top;
        e.right = rec.right;
        e.bottom = rec.bottom;
        e.nodeStart = rec.nodeStart;
        e.nodeCount = static_cast<std::uint8_t>(std::min<std::uint32_t>(rec.nodeCount, 255u));
        if (rec.nodeCount > 255u) {
            std::uint32_t remaining = rec.nodeCount;
            std::uint32_t start = rec.nodeStart;
            while (remaining > 0) {
                TQuadEntry part = e;
                part.nodeStart = start;
                part.nodeCount = static_cast<std::uint8_t>(std::min<std::uint32_t>(remaining, 255u));
                quads_.push_back(part);
                start += part.nodeCount;
                remaining -= part.nodeCount;
            }
        } else {
            quads_.push_back(e);
        }
    }
}

void CAreaResolver::BuildFaceQuads(std::int32_t left, std::int32_t top,
                                   std::int32_t right, std::int32_t bottom, int mode)
{
    faceTree_.Reset();
    if (!faceQuadInfo_ || !faceQuadData_)
        return;
    if (faceTree_.Construct(faceQuadInfo_, faceQuadData_, faceQuadBaseBit_, faceLevel_, faceBitCount_) != 0)
        return;
    faceTree_.FindStart(left, top, right, bottom);

    TQuadRecord rec;
    while (faceTree_.FindNext(rec, mode)) {
        TQuadEntry e;
        e.left = rec.left;
        e.top = rec.top;
        e.right = rec.right;
        e.bottom = rec.bottom;
        e.nodeStart = rec.nodeStart;
        e.nodeCount = static_cast<std::uint8_t>(std::min<std::uint32_t>(rec.nodeCount, 255u));
        quads_.push_back(e);
    }
}

void CAreaResolver::GetFirstQuad(std::uint32_t /*onScreenFlags*/, int quadType,
                                 std::int32_t left, std::int32_t top,
                                 std::int32_t right, std::int32_t bottom)
{
    quads_.clear();
    quadIndex_ = 0;
    active_ = false;

    if (quadType == 3 || quadType == 5) {
        BuildNodeQuads(left, top, right, bottom, (quadType == 5) ? 1 : 0);
    } else if (quadType == 4) {
        BuildFaceQuads(left, top, right, bottom, 0);
    } else {
        // Default to node quads.
        BuildNodeQuads(left, top, right, bottom, 0);
    }

    active_ = !quads_.empty();
}

bool CAreaResolver::GetNextQuad(std::int32_t& outNodeStart, std::int32_t& outNodeCount,
                                std::int32_t& outLeft, std::int32_t& outTop,
                                std::int32_t& outRight, std::int32_t& outBottom)
{
    if (!active_ || quadIndex_ >= quads_.size())
        return false;
    const TQuadEntry& e = quads_[quadIndex_++];
    outNodeStart = static_cast<std::int32_t>(e.nodeStart);
    outNodeCount = static_cast<std::int32_t>(e.nodeCount);
    outLeft = e.left;
    outTop = e.top;
    outRight = e.right;
    outBottom = e.bottom;
    return true;
}

} // namespace nav2
