// grid.vert - vertex shader.
// Runs once per rectangle corner. It just passes the position
// through, and hands the texture coordinate on to the fragment shader.
#version 330 core

layout(location = 0) in vec2 inPosition;   // corner position, -1..1
layout(location = 1) in vec2 inTexCoord;   // matching texture coordinate, 0..1

out vec2 texCoord;   // sent to the fragment shader (blended across the rectangle)

void main() {
    texCoord = inTexCoord;
    gl_Position = vec4(inPosition, 0.0, 1.0);
}
