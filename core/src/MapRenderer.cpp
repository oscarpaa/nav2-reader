#include "core/MapRenderer.hpp"

#include <GLES3/gl3.h>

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

} // namespace

MapRenderer::~MapRenderer() {
    Shutdown();
}

bool MapRenderer::Initialize() {
    if (!CreateProgram()) {
        return false;
    }

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(MapPoint), reinterpret_cast<void*>(0));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
    glLineWidth(2.0f);
    return true;
}

void MapRenderer::Shutdown() {
    if (vbo_ != 0) {
        glDeleteBuffers(1, &vbo_);
        vbo_ = 0;
    }
    if (vao_ != 0) {
        glDeleteVertexArrays(1, &vao_);
        vao_ = 0;
    }
    DestroyProgram();
    vertexCount_ = 0;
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

void MapRenderer::SetPolylines(const std::vector<MapPolyline>& polylines) {
    vertices_.clear();
    for (const MapPolyline& line : polylines) {
        for (size_t i = 1; i < line.points.size(); ++i) {
            vertices_.push_back(line.points[i - 1]);
            vertices_.push_back(line.points[i]);
        }
    }
    vertexCount_ = static_cast<int>(vertices_.size());
    UploadGeometry();
}

void MapRenderer::DrawFrame() {
    glViewport(0, 0, viewportWidth_, viewportHeight_);
    glClear(GL_COLOR_BUFFER_BIT);

    if (program_ == 0 || vao_ == 0 || vertexCount_ == 0) {
        return;
    }

    const std::array<float, 16> mvp = camera_.ViewProjectionMatrix();

    glUseProgram(program_);
    glUniformMatrix4fv(uMvp_, 1, GL_FALSE, mvp.data());
    glBindVertexArray(vao_);
    glDrawArrays(GL_LINES, 0, vertexCount_);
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
out vec4 outColor;
void main() {
    outColor = vec4(0.95, 0.78, 0.25, 1.0);
}
)";

    const GLuint v = CompileShader(GL_VERTEX_SHADER, vs);
    if (v == 0) {
        return false;
    }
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
    return true;
}

void MapRenderer::DestroyProgram() {
    if (program_ != 0) {
        glDeleteProgram(program_);
        program_ = 0;
    }
    uMvp_ = -1;
}

void MapRenderer::UploadGeometry() {
    if (vbo_ == 0) {
        return;
    }
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(vertices_.size() * sizeof(MapPoint)),
                 vertices_.data(),
                 GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

} // namespace core
