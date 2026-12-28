// CMapGeometry.cpp - high-level road geometry reader.
#include "nav2/CMapGeometry.hpp"

#include <algorithm>
#include <cstdint>
#include <set>
#include <utility>

namespace nav2 {

CMapGeometry::CMapGeometry(TBytes meta, TBytes cnode, TBytes cline,
                             std::uint32_t version)
    : meta_(std::move(meta))
    , cnode_(std::move(cnode))
    , cline_(std::move(cline))
    , data_(meta_, cnode_)
    , lines_(cline_, CLineFile::Locate(meta_, data_, cline_, version))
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
        std::uint32_t const lo = std::min(nodeId, line.targetId);
        std::uint32_t const hi = std::max(nodeId, line.targetId);
        bool duplicate = false;
        for (TRoadSegment const& existing : out) {
            if (std::min(existing.fromNode, existing.toNode) == lo
                && std::max(existing.fromNode, existing.toNode) == hi) {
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
        if (line.targetId < nodeId) {
            // The line is stored in the list of its later node but runs from
            // the target node to this node.
            segment.fromNode = line.targetId;
            segment.toNode = nodeId;
            segment.from = CGeoProjection::ToGeo(target.field04, target.field08);
            segment.to = CGeoProjection::ToGeo(node.field04, node.field08);
        } else {
            segment.fromNode = nodeId;
            segment.toNode = line.targetId;
            segment.from = from;
            segment.to = CGeoProjection::ToGeo(target.field04, target.field08);
        }
        segment.roadClass = line.roadClass;
        segment.subClass = line.subClass;
        segment.flags = line.flags;
        segment.rawClassCode = line.rawClassCode;
        segment.nameRef = line.nameRef;
        segment.ferry = line.ferry;
        if (!line.shapePoints.empty()) {
            // Shape deltas are relative to the first node of the segment.
            std::int32_t sx = node.field04;
            std::int32_t sy = node.field08;
            if (line.targetId < nodeId) {
                sx = target.field04;
                sy = target.field08;
            }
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
    std::function<bool(TRoadSegment const&)> const& visitor) const
{
    if (!Valid() || !visitor)
        return;
    std::vector<TRoadSegment> segments;
    segments.reserve(8);
    std::set<std::pair<std::uint32_t, std::uint32_t>> visited;
    for (std::uint32_t nodeId = 0; nodeId < data_.NodeCount(); ++nodeId) {
        if (!GetNodeSegments(nodeId, segments))
            continue;
        for (TRoadSegment const& segment : segments) {
            std::uint32_t const lo = std::min(segment.fromNode, segment.toNode);
            std::uint32_t const hi = std::max(segment.fromNode, segment.toNode);
            if (!visited.insert({lo, hi}).second)
                continue;
            if (!visitor(segment))
                return;
        }
    }
}

} // namespace nav2
