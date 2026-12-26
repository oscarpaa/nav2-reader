#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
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

struct MapLayer {
    LayerKind kind = LayerKind::Line;
    Color color{};
    std::vector<MapPoint> vertices;
    std::vector<std::uint16_t> indices;
    int minZoom = 0;
};

struct MapTile {
    float minX = 0.0f;
    float minY = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;
    std::vector<MapLayer> layers;
};

class MapDecoder {
public:
    struct SegmentData {
        float x0 = 0.0f;
        float y0 = 0.0f;
        float x1 = 0.0f;
        float y1 = 0.0f;
        std::uint8_t roadClass = 0;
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
    void RequestStop() { stopRequested_.store(true); }
    bool StopRequested() const { return stopRequested_.load(); }

private:
    void BuildTiles(const std::vector<SegmentData>& segments);

    mutable std::mutex mutex_;
    std::vector<MapTile> tiles_;
    float minX_ = 0.0f;
    float minY_ = 0.0f;
    float maxX_ = 0.0f;
    float maxY_ = 0.0f;
    std::atomic<bool> dirty_{false};
    std::atomic<bool> stopRequested_{false};
};

} // namespace core
