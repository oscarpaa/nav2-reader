#include "gl/MapRenderer.hpp"

#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>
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

int ZoomBucket(float zoom) {
    if (zoom <= 0.0f)
        return 0;
    const float v = std::log2(zoom * 8.0f);
    return static_cast<int>(std::floor(v));
}

} // namespace

MapRenderer::~MapRenderer() {
    Shutdown();
}

bool MapRenderer::Initialize() {
    if (!CreateProgram()) {
        return false;
    }
    glClearColor(0.93f, 0.92f, 0.88f, 1.0f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    return true;
}

void MapRenderer::Shutdown() {
    DestroyTiles();
    DestroyProgram();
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
}

void MapRenderer::SetTiles(const std::vector<MapTile>& tiles) {
    DestroyTiles();
    tiles_.reserve(tiles.size());

    for (const MapTile& srcTile : tiles) {
        GpuTile tile;
        tile.minX = srcTile.minX;
        tile.minY = srcTile.minY;
        tile.maxX = srcTile.maxX;
        tile.maxY = srcTile.maxY;
        tile.layers.reserve(srcTile.layers.size());

        for (const MapLayer& srcLayer : srcTile.layers) {
            if (srcLayer.vertices.empty())
                continue;

            GpuLayer layer;
            layer.kind = srcLayer.kind;
            layer.color = srcLayer.color;
            layer.minZoom = srcLayer.minZoom;
            layer.indexCount = srcLayer.indices.empty()
                ? static_cast<int>(srcLayer.vertices.size())
                : static_cast<int>(srcLayer.indices.size());

            glGenVertexArrays(1, &layer.vao);
            glGenBuffers(1, &layer.vbo);
            glBindVertexArray(layer.vao);
            glBindBuffer(GL_ARRAY_BUFFER, layer.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(srcLayer.vertices.size() * sizeof(MapPoint)),
                         srcLayer.vertices.data(),
                         GL_STATIC_DRAW);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(MapPoint), reinterpret_cast<void*>(0));

            if (!srcLayer.indices.empty()) {
                glGenBuffers(1, &layer.ibo);
                glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, layer.ibo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                             static_cast<GLsizeiptr>(srcLayer.indices.size() * sizeof(std::uint16_t)),
                             srcLayer.indices.data(),
                             GL_STATIC_DRAW);
            }

            glBindVertexArray(0);
            glBindBuffer(GL_ARRAY_BUFFER, 0);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);

            tile.layers.push_back(layer);
        }

        if (!tile.layers.empty())
            tiles_.push_back(std::move(tile));
    }
}

void MapRenderer::DrawFrame() {
    glViewport(0, 0, viewportWidth_, viewportHeight_);
    glClear(GL_COLOR_BUFFER_BIT);

    if (program_ == 0 || tiles_.empty()) {
        return;
    }

    const WorldAabb view = camera_.VisibleWorldAabb();
    const std::array<float, 16> mvp = camera_.ViewProjectionMatrix();
    const int zoomBucket = ZoomBucket(camera_.ZoomLevel());

    glUseProgram(program_);
    glUniformMatrix4fv(uMvp_, 1, GL_FALSE, mvp.data());

    std::vector<const GpuLayer*> fillLayers;
    std::vector<const GpuLayer*> lineLayers;

    for (const GpuTile& tile : tiles_) {
        WorldAabb tileAabb{tile.minX, tile.minY, tile.maxX, tile.maxY};
        if (!view.Intersects(tileAabb))
            continue;

        for (const GpuLayer& layer : tile.layers) {
            if (layer.vao == 0 || layer.indexCount == 0)
                continue;
            if (zoomBucket < layer.minZoom)
                continue;
            if (layer.kind == LayerKind::Fill)
                fillLayers.push_back(&layer);
            else
                lineLayers.push_back(&layer);
        }
    }

    std::sort(lineLayers.begin(), lineLayers.end(),
              [](const GpuLayer* a, const GpuLayer* b) {
                  return a->minZoom > b->minZoom;
              });

    auto drawLayer = [&](const GpuLayer& layer) {
        glUniform4f(uColor_, layer.color.r, layer.color.g, layer.color.b, layer.color.a);
        glBindVertexArray(layer.vao);
        if (layer.kind == LayerKind::Fill) {
            if (layer.ibo != 0)
                glDrawElements(GL_TRIANGLES, layer.indexCount, GL_UNSIGNED_SHORT, nullptr);
            else
                glDrawArrays(GL_TRIANGLES, 0, layer.indexCount);
        } else {
            if (layer.ibo != 0)
                glDrawElements(GL_LINES, layer.indexCount, GL_UNSIGNED_SHORT, nullptr);
            else
                glDrawArrays(GL_LINES, 0, layer.indexCount);
        }
    };

    for (const GpuLayer* layer : fillLayers)
        drawLayer(*layer);
    for (const GpuLayer* layer : lineLayers)
        drawLayer(*layer);

    glBindVertexArray(0);
    glUseProgram(0);
}

bool MapRenderer::CreateProgram() {
    const char* vs = R"(#version 300 es
layout(location = 0) in vec2 aPos;
uniform mat4 uMvp;
void main() {
    gl_Position = uMvp * vec4(aPos, 0.0, 1.0);
}
)";

    const char* fs = R"(#version 300 es
precision mediump float;
uniform vec4 uColor;
out vec4 outColor;
void main() {
    outColor = uColor;
}
)";

    const GLuint v = CompileShader(GL_VERTEX_SHADER, vs);
    if (v == 0)
        return false;
    const GLuint f = CompileShader(GL_FRAGMENT_SHADER, fs);
    if (f == 0) {
        glDeleteShader(v);
        return false;
    }

    program_ = glCreateProgram();
    glAttachShader(program_, v);
    glAttachShader(program_, f);
    glLinkProgram(program_);
    glDeleteShader(v);
    glDeleteShader(f);

    GLint ok = GL_FALSE;
    glGetProgramiv(program_, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetProgramiv(program_, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetProgramInfoLog(program_, len, nullptr, log.data());
        std::cerr << "Program link error: " << log << std::endl;
        DestroyProgram();
        return false;
    }

    uMvp_ = glGetUniformLocation(program_, "uMvp");
    uColor_ = glGetUniformLocation(program_, "uColor");
    return true;
}

void MapRenderer::DestroyProgram() {
    if (program_ != 0) {
        glDeleteProgram(program_);
        program_ = 0;
    }
    uMvp_ = -1;
    uColor_ = -1;
}

} // namespace core
