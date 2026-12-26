#pragma once

#include <cstdint>
#include <vector>

#include "core/Camera.hpp"
#include "core/MapDecoder.hpp"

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
    void SetPolylines(const std::vector<MapPolyline>& polylines);
    void DrawFrame();

private:
    bool CreateProgram();
    void DestroyProgram();
    void UploadGeometry();

    unsigned int program_ = 0;
    unsigned int vao_ = 0;
    unsigned int vbo_ = 0;
    int uMvp_ = -1;
    int vertexCount_ = 0;
    int viewportWidth_ = 1;
    int viewportHeight_ = 1;
    Camera camera_;
    std::vector<MapPoint> vertices_;
};

} // namespace core
