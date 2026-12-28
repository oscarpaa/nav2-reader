// CMapGeometry.hpp - high-level road geometry reader in geographic coordinates.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "nav2/CData.hpp"
#include "nav2/CGeoProjection.hpp"
#include "nav2/CLineFile.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

/// One road segment between two nodes, in decimal degrees.
struct TRoadSegment {
    TGeoPoint from;
    TGeoPoint to;
    std::uint32_t fromNode = 0;
    std::uint32_t toNode = 0;
    std::uint32_t roadClass = 0;
    std::uint32_t subClass = 0;
    std::uint32_t flags = 0;
    std::uint32_t rawClassCode = 0;
    std::uint32_t nameRef = 0;
    bool ferry = false;
    std::vector<TGeoPoint> shapePoints;
};

/// Combines the node, line and projection layers into a renderable road graph.
///
/// All three inputs are raw files: the decrypted .meta payload, cnode.dat and
/// cline.dat. Call Valid() before querying geometry.
class CMapGeometry {
public:
    CMapGeometry(TBytes meta, TBytes cnode, TBytes cline,
                 std::uint32_t version);

    bool Valid() const { return data_.Valid() && lines_.Valid(); }
    std::size_t NodeCount() const { return data_.NodeCount(); }
    CData const& Nodes() const { return data_; }
    CData& Nodes() { return data_; }
    CLineFile const& Lines() const { return lines_; }

    /// Decodes the geographic position of one node.
    bool GetNodeGeo(std::uint32_t nodeId, TGeoPoint& out) const;

    /// Decodes the outgoing road segments of one node.
    bool GetNodeSegments(std::uint32_t nodeId,
                         std::vector<TRoadSegment>& out) const;

    /// Visits every road segment once, oriented so fromNode <= toNode.
    /// Returning false from `visitor` stops the iteration.
    void ForEachSegment(
        std::function<bool(TRoadSegment const&)> const& visitor) const;

private:
    TBytes meta_;
    TBytes cnode_;
    TBytes cline_;
    CData data_;
    CLineFile lines_;
};

} // namespace nav2
