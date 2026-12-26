#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace core {

struct MapPoint {
    float x = 0.0f;
    float y = 0.0f;
};

struct MapPolyline {
    std::vector<MapPoint> points;
};

struct MapMesh {
    std::vector<MapPoint> vertices;
    std::vector<std::uint32_t> indices;
};

class MapDecoder {
public:
    bool Load(const std::string& path);
    const std::vector<MapPolyline>& Polylines() const { return polylines_; }
    float MinX() const { return minX_; }
    float MinY() const { return minY_; }
    float MaxX() const { return maxX_; }
    float MaxY() const { return maxY_; }

private:
    std::vector<MapPolyline> polylines_;
    float minX_ = 0.0f;
    float minY_ = 0.0f;
    float maxX_ = 0.0f;
    float maxY_ = 0.0f;
};

} // namespace core
