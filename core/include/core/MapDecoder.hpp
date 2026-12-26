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

private:
    std::vector<MapPolyline> polylines_;
};

} // namespace core
