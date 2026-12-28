#include "gl/MapRenderer.hpp"

#include <GLES3/gl3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>
#include <vector>

namespace core {
namespace {

GLuint CompileShader(GLenum type, const char* source) {
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint ok = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetShaderInfoLog(shader, len, nullptr, log.data());
        std::cerr << "Shader compile error: " << log << std::endl;
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

GLuint LinkProgram(const char* vsSource, const char* fsSource) {
    GLuint const v = CompileShader(GL_VERTEX_SHADER, vsSource);
    if (v == 0)
        return 0;
    GLuint const f = CompileShader(GL_FRAGMENT_SHADER, fsSource);
    if (f == 0) {
        glDeleteShader(v);
        return 0;
    }
    GLuint const program = glCreateProgram();
    glAttachShader(program, v);
    glAttachShader(program, f);
    glLinkProgram(program);
    glDeleteShader(v);
    glDeleteShader(f);

    GLint ok = GL_FALSE;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetProgramiv(program, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetProgramInfoLog(program, len, nullptr, log.data());
        std::cerr << "Program link error: " << log << std::endl;
        glDeleteProgram(program);
        return 0;
    }
    return program;
}

float ZoomLevel(float zoom) {
    if (zoom <= 0.0f)
        return 0.0f;
    return std::log2(zoom * 8.0f) * 2.0f;
}

int ZoomBucket(float zoom) {
    return static_cast<int>(std::floor(ZoomLevel(zoom)));
}

float LodAlpha(float zoomLevel, int minZoom) {
    if (minZoom <= 0)
        return 1.0f;
    const float d = zoomLevel - static_cast<float>(minZoom);
    const float fade = 2.0f;
    if (d <= -fade)
        return 0.0f;
    if (d >= 0.0f)
        return 1.0f;
    return (d + fade) / fade;
}

} // namespace

MapRenderer::~MapRenderer() {
    Shutdown();
}

bool MapRenderer::Initialize() {
    if (!CreatePrograms())
        return false;
    glClearColor(0.93f, 0.92f, 0.88f, 1.0f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    return true;
}

void MapRenderer::Shutdown() {
    DestroyTiles();
    DestroyPrograms();
    tilesSource_ = nullptr;
}

void MapRenderer::SetViewport(int width, int height) {
    viewportWidth_ = width > 0 ? width : 1;
    viewportHeight_ = height > 0 ? height : 1;
    camera_.SetViewport(viewportWidth_, viewportHeight_);
    glViewport(0, 0, viewportWidth_, viewportHeight_);
}

void MapRenderer::SetCamera(const Camera& camera) {
    camera_ = camera;
    camera_.SetViewport(viewportWidth_, viewportHeight_);
}

void MapRenderer::DestroyTiles() {
    for (GpuTile& tile : tiles_) {
        for (GpuLayer& layer : tile.layers) {
            if (layer.ibo != 0) {
                glDeleteBuffers(1, &layer.ibo);
                layer.ibo = 0;
            }
            if (layer.vbo != 0) {
                glDeleteBuffers(1, &layer.vbo);
                layer.vbo = 0;
            }
            if (layer.vao != 0) {
                glDeleteVertexArrays(1, &layer.vao);
                layer.vao = 0;
            }
        }
    }
    tiles_.clear();
    uploadedBucket_ = -1;
}

void MapRenderer::SetTiles(const std::vector<MapTile>& tiles) {
    tilesSource_ = &tiles;
    DestroyTiles();
    tiles_.reserve(tiles.size());
    UploadTiles(ZoomBucket(camera_.ZoomLevel()));
}

void MapRenderer::UploadTiles(int zoomBucket) {
    DestroyTiles();
    if (tilesSource_ == nullptr)
        return;
    tiles_.reserve(tilesSource_->size());

    for (const MapTile& srcTile : *tilesSource_) {
        GpuTile tile;
        tile.minX = srcTile.minX;
        tile.minY = srcTile.minY;
        tile.maxX = srcTile.maxX;
        tile.maxY = srcTile.maxY;
        tile.layers.reserve(srcTile.layers.size());

        for (const MapLayer& srcLayer : srcTile.layers) {
            if (zoomBucket + 1 < srcLayer.minZoom)
                continue;
            bool const isFill = srcLayer.kind == LayerKind::Fill;
            if (isFill ? srcLayer.vertices.empty() || srcLayer.indices.empty()
                       : srcLayer.lineVertices.empty() || srcLayer.indices.empty())
                continue;

            GpuLayer layer;
            layer.kind = srcLayer.kind;
            layer.color = srcLayer.color;
            layer.minZoom = srcLayer.minZoom;
            layer.zOrder = srcLayer.zOrder;
            layer.indexCount = static_cast<int>(srcLayer.indices.size());

            glGenVertexArrays(1, &layer.vao);
            glGenBuffers(1, &layer.vbo);
            glBindVertexArray(layer.vao);
            glBindBuffer(GL_ARRAY_BUFFER, layer.vbo);
            if (isFill) {
                glBufferData(GL_ARRAY_BUFFER,
                             static_cast<GLsizeiptr>(srcLayer.vertices.size() * sizeof(MapPoint)),
                             srcLayer.vertices.data(), GL_STATIC_DRAW);
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(MapPoint), nullptr);
            } else {
                glBufferData(GL_ARRAY_BUFFER,
                             static_cast<GLsizeiptr>(srcLayer.lineVertices.size() * sizeof(TLineVertex)),
                             srcLayer.lineVertices.data(), GL_STATIC_DRAW);
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(TLineVertex), nullptr);
                glEnableVertexAttribArray(1);
                glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(TLineVertex),
                                      reinterpret_cast<void*>(offsetof(TLineVertex, ox)));
                glEnableVertexAttribArray(2);
                glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(TLineVertex),
                                      reinterpret_cast<void*>(offsetof(TLineVertex, r)));
            }

            glGenBuffers(1, &layer.ibo);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, layer.ibo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(srcLayer.indices.size() * sizeof(std::uint16_t)),
                         srcLayer.indices.data(), GL_STATIC_DRAW);

            glBindVertexArray(0);
            glBindBuffer(GL_ARRAY_BUFFER, 0);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
            tile.layers.push_back(layer);
        }

        if (!tile.layers.empty())
            tiles_.push_back(std::move(tile));
    }
    uploadedBucket_ = zoomBucket;
}

void MapRenderer::DrawFrame() {
    glViewport(0, 0, viewportWidth_, viewportHeight_);
    glClear(GL_COLOR_BUFFER_BIT);

    if (fillProgram_ == 0 || lineProgram_ == 0 || tilesSource_ == nullptr)
        return;

    const float zoomLevel = ZoomLevel(camera_.ZoomLevel());
    int const zoomBucket = static_cast<int>(std::floor(zoomLevel));
    if (zoomBucket != uploadedBucket_)
        UploadTiles(zoomBucket);

    WorldAabb const view = camera_.VisibleWorldAabb();
    std::array<float, 16> const mvp = camera_.ViewProjectionMatrix();
    float const worldPerPixel = 2.0f / (static_cast<float>(viewportHeight_) * camera_.ZoomLevel());

    std::vector<const GpuLayer*> fillLayers;
    std::vector<const GpuLayer*> lineLayers;

    for (const GpuTile& tile : tiles_) {
        WorldAabb tileAabb{tile.minX, tile.minY, tile.maxX, tile.maxY};
        if (!view.Intersects(tileAabb))
            continue;
        for (const GpuLayer& layer : tile.layers) {
            if (layer.vao == 0 || layer.indexCount == 0)
                continue;
            if (LodAlpha(zoomLevel, layer.minZoom) <= 0.0f)
                continue;
            if (layer.kind == LayerKind::Fill)
                fillLayers.push_back(&layer);
            else
                lineLayers.push_back(&layer);
        }
    }

    std::stable_sort(fillLayers.begin(), fillLayers.end(),
                     [](const GpuLayer* a, const GpuLayer* b) {
                         return a->zOrder < b->zOrder;
                     });
    std::sort(lineLayers.begin(), lineLayers.end(),
              [](const GpuLayer* a, const GpuLayer* b) {
                  return a->minZoom > b->minZoom;
              });

    glUseProgram(fillProgram_);
    glUniformMatrix4fv(uFillMvp_, 1, GL_FALSE, mvp.data());
    for (const GpuLayer* layer : fillLayers) {
        const float a = LodAlpha(zoomLevel, layer->minZoom);
        glUniform4f(uFillColor_, layer->color.r, layer->color.g, layer->color.b, layer->color.a * a);
        glBindVertexArray(layer->vao);
        glDrawElements(GL_TRIANGLES, layer->indexCount, GL_UNSIGNED_SHORT, nullptr);
    }

    glUseProgram(lineProgram_);
    glUniformMatrix4fv(uLineMvp_, 1, GL_FALSE, mvp.data());
    glUniform1f(uLineWorldPerPixel_, worldPerPixel);
    for (const GpuLayer* layer : lineLayers) {
        const float a = LodAlpha(zoomLevel, layer->minZoom);
        glUniform1f(uLineAlpha_, a);
        glBindVertexArray(layer->vao);
        glDrawElements(GL_TRIANGLES, layer->indexCount, GL_UNSIGNED_SHORT, nullptr);
    }

    glBindVertexArray(0);
    glUseProgram(0);
}

bool MapRenderer::CreatePrograms() {
    const char* fillVs = R"(#version 300 es
layout(location = 0) in vec2 aPos;
uniform mat4 uMvp;
void main() {
    gl_Position = uMvp * vec4(aPos, 0.0, 1.0);
}
)";
    const char* fillFs = R"(#version 300 es
precision mediump float;
uniform vec4 uColor;
out vec4 outColor;
void main() {
    outColor = uColor;
}
)";
    const char* lineVs = R"(#version 300 es
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aOffset;
layout(location = 2) in vec4 aColor;
uniform mat4 uMvp;
uniform float uWorldPerPixel;
out vec4 vColor;
void main() {
    vColor = aColor;
    gl_Position = uMvp * vec4(aPos + aOffset * uWorldPerPixel, 0.0, 1.0);
}
)";
    const char* lineFs = R"(#version 300 es
precision mediump float;
in vec4 vColor;
uniform float uAlpha;
out vec4 outColor;
void main() {
    outColor = vec4(vColor.rgb, vColor.a * uAlpha);
}
)";

    fillProgram_ = LinkProgram(fillVs, fillFs);
    lineProgram_ = LinkProgram(lineVs, lineFs);
    if (fillProgram_ == 0 || lineProgram_ == 0) {
        DestroyPrograms();
        return false;
    }
    uFillMvp_ = glGetUniformLocation(fillProgram_, "uMvp");
    uFillColor_ = glGetUniformLocation(fillProgram_, "uColor");
    uLineMvp_ = glGetUniformLocation(lineProgram_, "uMvp");
    uLineWorldPerPixel_ = glGetUniformLocation(lineProgram_, "uWorldPerPixel");
    uLineAlpha_ = glGetUniformLocation(lineProgram_, "uAlpha");
    return true;
}

void MapRenderer::DestroyPrograms() {
    if (fillProgram_ != 0) {
        glDeleteProgram(fillProgram_);
        fillProgram_ = 0;
    }
    if (lineProgram_ != 0) {
        glDeleteProgram(lineProgram_);
        lineProgram_ = 0;
    }
    uFillMvp_ = -1;
    uFillColor_ = -1;
    uLineMvp_ = -1;
    uLineWorldPerPixel_ = -1;
    uLineAlpha_ = -1;
}

} // namespace core
