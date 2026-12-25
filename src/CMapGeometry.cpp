// CMapGeometry.cpp - high-level road geometry reader.
#include "nav2/CMapGeometry.hpp"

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
    if (!lines_.GetLineProperties(node, properties))
        return false;

    TGeoPoint const from = CGeoProjection::ToGeo(node.field04, node.field08);
    out.reserve(properties.size());
    for (TLineProperties const& line : properties) {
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
    std::vector<TRoadSegment> segments;
    for (std::uint32_t nodeId = 0; nodeId < data_.NodeCount(); ++nodeId) {
        if (!GetNodeSegments(nodeId, segments))
            continue;
        for (TRoadSegment const& segment : segments) {
            if (segment.fromNode > segment.toNode)
                continue;
            if (!visitor(segment))
                return;
        }
    }
}

} // namespace nav2
