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
    };

    struct GpuTile {
        float minX = 0.0f;
        float minY = 0.0f;
        float maxX = 0.0f;
        float maxY = 0.0f;
        std::vector<GpuLayer> layers;
    };

    bool CreateProgram();
    void DestroyProgram();
    void DestroyTiles();

    unsigned int program_ = 0;
    int uMvp_ = -1;
    int uColor_ = -1;
    int viewportWidth_ = 1;
    int viewportHeight_ = 1;
    Camera camera_;
    std::vector<GpuTile> tiles_;
};

} // namespace core
