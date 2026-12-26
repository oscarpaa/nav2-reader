#pragma once

#include <array>

namespace core {

class Camera {
public:
    void SetViewport(int width, int height);
    void Pan(float dxPixels, float dyPixels);
    void Zoom(float factor, float centerX, float centerY);
    void Rotate(float radians);

    std::array<float, 16> ViewProjectionMatrix() const;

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
