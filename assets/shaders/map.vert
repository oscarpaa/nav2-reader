#version 300 es
layout(location = 0) in vec2 aPos;
uniform mat4 uMvp;
void main() {
    gl_Position = uMvp * vec4(aPos, 0.0, 1.0);
}
