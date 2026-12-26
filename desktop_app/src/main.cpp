#include <GLFW/glfw3.h>

#include <algorithm>
#include <iostream>
#include <string>

#include "core/Camera.hpp"
#include "core/MapDecoder.hpp"
#include "core/MapRenderer.hpp"

namespace {

struct AppState {
    core::Camera camera;
    core::MapRenderer renderer;
    bool dragging = false;
    double lastX = 0.0;
    double lastY = 0.0;
    int width = 1;
    int height = 1;
};

void FramebufferSizeCallback(GLFWwindow* window, int width, int height) {
    auto* state = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (state == nullptr) {
        return;
    }
    state->width = width > 0 ? width : 1;
    state->height = height > 0 ? height : 1;
    state->renderer.SetViewport(state->width, state->height);
    state->camera.SetViewport(state->width, state->height);
}

void MouseButtonCallback(GLFWwindow* window, int button, int action, int /*mods*/) {
    auto* state = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (state == nullptr) {
        return;
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (action == GLFW_PRESS) {
            state->dragging = true;
            glfwGetCursorPos(window, &state->lastX, &state->lastY);
        } else if (action == GLFW_RELEASE) {
            state->dragging = false;
        }
    }
}

void CursorPosCallback(GLFWwindow* window, double x, double y) {
    auto* state = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (state == nullptr || !state->dragging) {
        return;
    }
    const float dx = static_cast<float>(x - state->lastX);
    const float dy = static_cast<float>(y - state->lastY);
    state->camera.Pan(dx, dy);
    state->lastX = x;
    state->lastY = y;
}

void ScrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset) {
    auto* state = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (state == nullptr) {
        return;
    }
    const float factor = (yoffset > 0.0) ? 1.1f : 0.9f;
    state->camera.Zoom(factor, 0.0f, 0.0f);
}

} // namespace

int main(int argc, char** argv) {
    std::string mapPath;
    if (argc > 1) {
        mapPath = argv[1];
    }

    core::MapDecoder decoder;
    if (!decoder.Load(mapPath)) {
        std::cerr << "Warning: could not load map" << std::endl;
    }

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return 1;
    }

    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "Map Engine (Desktop)", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    AppState state;
    glfwSetWindowUserPointer(window, &state);
    glfwSetFramebufferSizeCallback(window, FramebufferSizeCallback);
    glfwSetMouseButtonCallback(window, MouseButtonCallback);
    glfwSetCursorPosCallback(window, CursorPosCallback);
    glfwSetScrollCallback(window, ScrollCallback);

    glfwGetFramebufferSize(window, &state.width, &state.height);

    if (!state.renderer.Initialize()) {
        std::cerr << "Failed to initialize renderer" << std::endl;
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
    state.renderer.SetViewport(state.width, state.height);
    state.camera.SetViewport(state.width, state.height);

    if (!decoder.Polylines().empty()) {
        state.renderer.SetPolylines(decoder.Polylines());
        const float cx = (decoder.MinX() + decoder.MaxX()) * 0.5f;
        const float cy = (decoder.MinY() + decoder.MaxY()) * 0.5f;
        const float spanX = std::max(0.001f, decoder.MaxX() - decoder.MinX());
        const float spanY = std::max(0.001f, decoder.MaxY() - decoder.MinY());
        // Set initial camera by panning/zooming from origin.
        // Move center to map center.
        state.camera.Pan(-cx * 0.0f, 0.0f); // no-op
        // We'll set by recreating camera with desired center.
        core::Camera cam;
        cam.SetViewport(state.width, state.height);
        // Approximate: place center by panning from default (0,0).
        // Default view is [-aspect/zoom, aspect/zoom] so center is 0,0.
        // Pan moves center by -dx*scale. We want center = (cx,cy).
        // Easier: use Zoom/Pan sequence.
        // Start at 0,0, zoom 1 -> visible height 2 units.
        // Want visible height = spanY*1.1
        const float desiredHeight = spanY * 1.1f;
        const float zoom = 2.0f / desiredHeight;
        cam.Zoom(zoom, 0.0f, 0.0f);
        // Now move center from 0,0 to cx,cy: Pan(-dxPixels,...) not convenient.
        // Directly pan in world units by converting: Pan shifts center by (-dx*scale, +dy*scale)
        // We want delta center = (cx, cy)
        const float scale = 2.0f / (static_cast<float>(state.height) * cam.ZoomLevel());
        // deltaCenterX = -dxPixels * scale => dxPixels = -deltaCenterX/scale
        // deltaCenterY = +dyPixels * scale => dyPixels = deltaCenterY/scale
        cam.Pan(-cx / scale, cy / scale);
        state.camera = cam;
    }

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        state.renderer.SetCamera(state.camera);
        state.renderer.DrawFrame();
        glfwSwapBuffers(window);
    }

    state.renderer.Shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
