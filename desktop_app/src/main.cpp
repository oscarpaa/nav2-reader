#include <GLFW/glfw3.h>

#include <iostream>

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
};

void FramebufferSizeCallback(GLFWwindow* window, int width, int height) {
    auto* state = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (state == nullptr) {
        return;
    }
    state->renderer.SetViewport(width, height);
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

int main() {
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

    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(window, &width, &height);

    if (!state.renderer.Initialize()) {
        std::cerr << "Failed to initialize renderer" << std::endl;
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
    state.renderer.SetViewport(width, height);

    core::MapDecoder decoder;
    decoder.Load("");
    state.renderer.SetPolylines(decoder.Polylines());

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
