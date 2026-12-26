#pragma once

#include <array>

namespace core {

struct WorldAabb {
    float minX = 0.0f;
    float minY = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;

    bool Intersects(WorldAabb const& other) const {
        return !(maxX < other.minX || minX > other.maxX || maxY < other.minY || minY > other.maxY);
    }
};

class Camera {
public:
    void SetViewport(int width, int height);
    void Pan(float dxPixels, float dyPixels);
    void Zoom(float factor, float centerX, float centerY);
    void Rotate(float radians);

    std::array<float, 16> ViewProjectionMatrix() const;
    WorldAabb VisibleWorldAabb() const;

    float ZoomLevel() const { return zoom_; }
    float CenterX() const { return centerX_; }
    float CenterY() const { return centerY_; }

private:
    int width_ = 1;
    int height_ = 1;
    float centerX_ = 0.0f;
    float centerY_ = 0.0f;
    float zoom_ = 1.0f;
    float rotationRadians_ = 0.0f;
};

} // namespace core
