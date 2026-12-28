#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace core {

struct MapPoint {
    float x = 0.0f;
    float y = 0.0f;
};

struct Color {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};

enum class LayerKind : std::uint8_t {
    Fill = 0,
    Line = 1,
};

/// One road ribbon vertex: map position plus a perpendicular offset in pixels.
struct TLineVertex {
    float x = 0.0f;
    float y = 0.0f;
    float ox = 0.0f;
    float oy = 0.0f;
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;
    std::uint8_t a = 255;
};

struct MapLayer {
    LayerKind kind = LayerKind::Line;
    Color color{};
    float widthPx = 1.0f;
    std::vector<MapPoint> vertices;
    std::vector<TLineVertex> lineVertices;
    std::vector<std::uint16_t> indices;
    int minZoom = 0;
    int zOrder = 0;
};

struct MapTile {
    float minX = 0.0f;
    float minY = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;
    std::vector<MapLayer> layers;
};

struct TileCoordHash {
    std::size_t operator()(const std::pair<int, int>& k) const noexcept {
        return (static_cast<std::size_t>(static_cast<std::uint32_t>(k.first)) * 73856093u)
             ^ (static_cast<std::size_t>(static_cast<std::uint32_t>(k.second)) * 19349663u);
    }
};

class MapDecoder {
public:
    struct SegmentData {
        float x0 = 0.0f;
        float y0 = 0.0f;
        float x1 = 0.0f;
        float y1 = 0.0f;
        std::uint8_t roadClass = 0;
        std::uint8_t classNibble = 0;
        std::uint8_t subClass = 0;
        std::uint32_t fromNode = 0;
        std::uint32_t toNode = 0;
    };

    struct FaceData {
        std::vector<MapPoint> points;
        std::uint32_t type = 0;
    };

    bool Load(const std::string& path, const std::string& ttgoBifPath);
    const std::vector<MapTile>& Tiles() const { return tiles_; }
    float MinX() const { return minX_; }
    float MinY() const { return minY_; }
    float MaxX() const { return maxX_; }
    float MaxY() const { return maxY_; }

    bool HasUpdate() const { return dirty_.load(); }
    std::vector<MapTile> TakeTilesSnapshot();
    void GetBounds(float& minX, float& minY, float& maxX, float& maxY) const;


private:
    void BuildTiles(std::vector<SegmentData> segments, bool takeFaceLayers);

    mutable std::mutex mutex_;
    std::vector<MapTile> tiles_;
    std::unordered_map<std::pair<int, int>, std::vector<MapLayer>, TileCoordHash> faceLayers_;
    float minX_ = 0.0f;
    float minY_ = 0.0f;
    float maxX_ = 0.0f;
    float maxY_ = 0.0f;
    std::atomic<bool> dirty_{false};
};

} // namespace core
