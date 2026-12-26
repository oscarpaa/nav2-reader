#include "gl/Camera.hpp"

#include <cmath>

namespace core {
namespace {

std::array<float, 16> Identity() {
    return {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    };
}

std::array<float, 16> Multiply(const std::array<float, 16>& a, const std::array<float, 16>& b) {
    std::array<float, 16> r{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            r[col * 4 + row] =
                a[0 * 4 + row] * b[col * 4 + 0] +
                a[1 * 4 + row] * b[col * 4 + 1] +
                a[2 * 4 + row] * b[col * 4 + 2] +
                a[3 * 4 + row] * b[col * 4 + 3];
        }
    }
    return r;
}

} // namespace

void Camera::SetViewport(int width, int height) {
    width_ = width > 0 ? width : 1;
    height_ = height > 0 ? height : 1;
}

void Camera::Pan(float dxPixels, float dyPixels) {
    const float scale = 2.0f / (static_cast<float>(height_) * zoom_);
    centerX_ -= dxPixels * scale;
    centerY_ += dyPixels * scale;
}

void Camera::Zoom(float factor, float /*centerX*/, float /*centerY*/) {
    if (factor <= 0.0f) {
        return;
    }
    zoom_ *= factor;
    if (zoom_ < 0.01f) {
        zoom_ = 0.01f;
    }
    if (zoom_ > 10000.0f) {
        zoom_ = 10000.0f;
    }
}

void Camera::Rotate(float radians) {
    rotationRadians_ += radians;
}

WorldAabb Camera::VisibleWorldAabb() const {
    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    const float halfH = 1.0f / zoom_;
    const float halfW = halfH * aspect;
    WorldAabb aabb;
    aabb.minX = centerX_ - halfW;
    aabb.maxX = centerX_ + halfW;
    aabb.minY = centerY_ - halfH;
    aabb.maxY = centerY_ + halfH;
    return aabb;
}

std::array<float, 16> Camera::ViewProjectionMatrix() const {
    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    const float halfH = 1.0f / zoom_;
    const float halfW = halfH * aspect;

    const float left = centerX_ - halfW;
    const float right = centerX_ + halfW;
    const float bottom = centerY_ - halfH;
    const float top = centerY_ + halfH;

    std::array<float, 16> ortho = Identity();
    ortho[0] = 2.0f / (right - left);
    ortho[5] = 2.0f / (top - bottom);
    ortho[10] = -1.0f;
    ortho[12] = -(right + left) / (right - left);
    ortho[13] = -(top + bottom) / (top - bottom);

    const float c = std::cos(rotationRadians_);
    const float s = std::sin(rotationRadians_);
    std::array<float, 16> rot = Identity();
    rot[0] = c;
    rot[1] = s;
    rot[4] = -s;
    rot[5] = c;

    return Multiply(ortho, rot);
}

} // namespace core
