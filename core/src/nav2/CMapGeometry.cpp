// CMapGeometry.cpp - high-level road geometry reader.
#include "nav2/CMapGeometry.hpp"

#include <cstdint>
#include <unordered_set>
#include <utility>

namespace nav2 {

CMapGeometry::CMapGeometry(TBytes meta, TBytes cnode, TBytes cline)
    : meta_(std::move(meta))
    , cnode_(std::move(cnode))
    , cline_(std::move(cline))
    , data_(meta_, cnode_)
    , lines_(cline_, CLineFile::Locate(meta_, data_, cline_))
{
}

bool CMapGeometry::GetNodeGeo(std::uint32_t nodeId, TGeoPoint& out) const
{
    TNodeRec node;
    if (!data_.GetNode(nodeId, node))
        return false;
    out = CGeoProjection::ToGeo(node.field04, node.field08);
    return true;
}

bool CMapGeometry::GetNodeSegments(std::uint32_t nodeId,
                                   std::vector<TRoadSegment>& out) const
{
    out.clear();
    TNodeRec node;
    if (!data_.GetNode(nodeId, node))
        return false;

    std::vector<TLineProperties> properties;
    std::int64_t nextBp = -1;
    TNodeRec next;
    if (data_.GetNode(nodeId + 1, next))
        nextBp = lines_.LineFileBitPosition(next);
    if (!lines_.GetLineProperties(node, properties, nullptr, nextBp))
        return false;

    TGeoPoint const from = CGeoProjection::ToGeo(node.field04, node.field08);
    out.reserve(properties.size());
    for (TLineProperties const& line : properties) {
        bool duplicate = false;
        for (TRoadSegment const& existing : out) {
            if (existing.toNode == line.targetId) {
                duplicate = true;
                break;
            }
        }
        if (duplicate)
            continue;
        TNodeRec target;
        if (!data_.GetNode(line.targetId, target))
            continue;
        TRoadSegment segment;
        segment.from = from;
        segment.to = CGeoProjection::ToGeo(target.field04, target.field08);
        segment.fromNode = nodeId;
        segment.toNode = line.targetId;
        segment.roadClass = line.roadClass;
        segment.subClass = line.subClass;
        segment.flags = line.flags;
        segment.nameRef = line.nameRef;
        if (!line.shapePoints.empty()) {
            std::int32_t sx = node.field04;
            std::int32_t sy = node.field08;
            segment.shapePoints.reserve(line.shapePoints.size());
            for (const auto& sp : line.shapePoints) {
                sx += sp.dx;
                sy += sp.dy;
                segment.shapePoints.push_back(CGeoProjection::ToGeo(sx, sy));
            }
        }
        out.push_back(segment);
    }
    return true;
}

void CMapGeometry::ForEachSegment(
    std::function<bool(TRoadSegment const&)> const& visitor,
    std::atomic<bool> const* stopRequested) const
{
    if (!Valid() || !visitor)
        return;
    std::vector<TRoadSegment> segments;
    segments.reserve(8);
    for (std::uint32_t nodeId = 0; nodeId < data_.NodeCount(); ++nodeId) {
        if (stopRequested != nullptr && stopRequested->load())
            return;
        if (!GetNodeSegments(nodeId, segments))
            continue;
        for (TRoadSegment const& segment : segments) {
            if (segment.toNode >= nodeId)
                continue;
            if (!visitor(segment))
                return;
        }
    }
}

} // namespace nav2
