#pragma once

#include <cstdint>
#include <vector>

#include "gl/Camera.hpp"
#include "gl/MapDecoder.hpp"

namespace core {

class MapRenderer {
public:
    MapRenderer() = default;
    ~MapRenderer();

    MapRenderer(const MapRenderer&) = delete;
    MapRenderer& operator=(const MapRenderer&) = delete;

    bool Initialize();
    void Shutdown();
    void SetViewport(int width, int height);
    void SetCamera(const Camera& camera);
    void SetTiles(const std::vector<MapTile>& tiles);
    void DrawFrame();

private:
    struct GpuLayer {
        unsigned int vao = 0;
        unsigned int vbo = 0;
        unsigned int ibo = 0;
        int indexCount = 0;
        LayerKind kind = LayerKind::Line;
        Color color{};
        int minZoom = 0;
        int zOrder = 0;
    };

    struct GpuTile {
        float minX = 0.0f;
        float minY = 0.0f;
        float maxX = 0.0f;
        float maxY = 0.0f;
        std::vector<GpuLayer> layers;
    };

    bool CreatePrograms();
    void DestroyPrograms();
    void DestroyTiles();
    void UploadTiles(int zoomBucket);

    unsigned int fillProgram_ = 0;
    unsigned int lineProgram_ = 0;
    int uFillMvp_ = -1;
    int uFillColor_ = -1;
    int uLineMvp_ = -1;
    int uLineWorldPerPixel_ = -1;
    int uLineAlpha_ = -1;
    int viewportWidth_ = 1;
    int viewportHeight_ = 1;
    int uploadedBucket_ = -1;
    Camera camera_;
    std::vector<GpuTile> tiles_;
    const std::vector<MapTile>* tilesSource_ = nullptr;
};

} // namespace core
