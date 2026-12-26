#include <GLFW/glfw3.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

#include "gl/Camera.hpp"
#include "gl/MapDecoder.hpp"
#include "gl/MapRenderer.hpp"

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
    if (argc < 3) {
        std::cerr << "Usage: " << (argc > 0 ? argv[0] : "map_desktop") << " <map_path> <ttgo.bif>" << std::endl;
        return 1;
    }

    const std::string mapPath = argv[1];
    const std::string ttgoBifPath = argv[2];
    const std::string mapName = std::filesystem::path(mapPath).filename().string();

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return 1;
    }

    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "Nav2 | Loading...", nullptr, nullptr);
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

    core::MapDecoder decoder;
    std::atomic<bool> loaded{false};
    std::atomic<bool> loadOk{false};
    std::thread loader([&]() {
        loadOk = decoder.Load(mapPath, ttgoBifPath);
        loaded.store(true);
    });

    bool applied = false;
    double lastTileUpdate = 0.0;
    bool closeRequested = false;
    while (!closeRequested || !loaded.load()) {
        glfwPollEvents();
        if (glfwWindowShouldClose(window)) {
            glfwSetWindowShouldClose(window, GLFW_FALSE);
            closeRequested = true;
            decoder.RequestStop();
        }

        const double now = glfwGetTime();
        if (decoder.HasUpdate() && (now - lastTileUpdate > 0.5 || loaded.load())) {
            auto tiles = decoder.TakeTilesSnapshot();
            float minX = 0, minY = 0, maxX = 0, maxY = 0;
            decoder.GetBounds(minX, minY, maxX, maxY);
            if (!tiles.empty()) {
                state.renderer.SetTiles(tiles);
                if (!applied) {
                    applied = true;
                    const float cx = (minX + maxX) * 0.5f;
                    const float cy = (minY + maxY) * 0.5f;
                    const float spanY = std::max(0.001f, maxY - minY);
                    core::Camera cam;
                    cam.SetViewport(state.width, state.height);
                    const float desiredHeight = spanY * 1.1f;
                    const float zoom = 2.0f / desiredHeight;
                    cam.Zoom(zoom, 0.0f, 0.0f);
                    const float scale = 2.0f / (static_cast<float>(state.height) * cam.ZoomLevel());
                    cam.Pan(-cx / scale, cy / scale);
                    state.camera = cam;
                }
            }
            lastTileUpdate = now;
        }

        if (loaded.load() && !applied && !loadOk.load()) {
            std::cerr << "Could not load map: " << mapPath << std::endl;
            applied = true;
        }

        state.renderer.SetCamera(state.camera);
        state.renderer.DrawFrame();

        char title[256];
        if (closeRequested) {
            std::snprintf(title, sizeof(title), "Nav2 | %s | Closing...", mapName.c_str());
        } else if (!loaded.load()) {
            std::snprintf(title, sizeof(title), "Nav2 | %s | Loading...", mapName.c_str());
        } else {
            std::snprintf(title, sizeof(title), "Map Engine - %s | lon %.5f lat %.5f | zoom %.2f",
                          mapName.c_str(), state.camera.CenterX(), state.camera.CenterY(), state.camera.ZoomLevel());
        }
        glfwSetWindowTitle(window, title);

        glfwSwapBuffers(window);
    }

    if (loader.joinable())
        loader.join();
    state.renderer.Shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
