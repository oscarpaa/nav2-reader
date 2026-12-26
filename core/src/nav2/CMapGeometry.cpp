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
        out.push_back(segment);
    }
    return true;
}

void CMapGeometry::ForEachSegment(
    std::function<bool(TRoadSegment const&)> const& visitor) const
{
    if (!Valid() || !visitor)
        return;
    std::unordered_set<std::uint64_t> seen;
    seen.reserve(data_.NodeCount());
    std::vector<TRoadSegment> segments;
    for (std::uint32_t nodeId = 0; nodeId < data_.NodeCount(); ++nodeId) {
        if (!GetNodeSegments(nodeId, segments))
            continue;
        for (TRoadSegment const& segment : segments) {
            std::uint32_t from = segment.fromNode;
            std::uint32_t to = segment.toNode;
            TGeoPoint fromGeo = segment.from;
            TGeoPoint toGeo = segment.to;
            if (from > to) {
                std::swap(from, to);
                std::swap(fromGeo, toGeo);
            }
            if (from == to)
                continue;
            const std::uint64_t key = (static_cast<std::uint64_t>(from) << 32) | static_cast<std::uint64_t>(to);
            if (!seen.insert(key).second)
                continue;
            TRoadSegment oriented;
            oriented.from = fromGeo;
            oriented.to = toGeo;
            oriented.fromNode = from;
            oriented.toNode = to;
            oriented.roadClass = segment.roadClass;
            oriented.subClass = segment.subClass;
            oriented.flags = segment.flags;
            oriented.nameRef = segment.nameRef;
            if (!visitor(oriented))
                return;
        }
    }
}

} // namespace nav2
