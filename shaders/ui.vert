// ui.vert - vertex shader for the interface (panels, buttons, text, circles).
// The UI works in screen pixels with (0,0) at the TOP-left; OpenGL wants
// -1..+1 with +1 at the TOP. This shader converts between the two.
#version 330 core

layout(location = 0) in vec2 inPosition;    // pixels, top-left origin
layout(location = 1) in vec2 inTexCoord;    // font texture position, or 0..1 across a circle
layout(location = 2) in vec4 inColor;
layout(location = 3) in float inMode;       // 0 = plain rectangle, 1 = letter, 2 = circle
layout(location = 4) in float inRingInner;  // circles: inner edge of a ring (0 = filled)

uniform vec2 screenSize;   // window size in pixels

out vec2 texCoord;
out vec4 color;
out float mode;
out float ringInner;

void main() {
    vec2 ndc = vec2(inPosition.x / screenSize.x * 2.0 - 1.0,
                    1.0 - inPosition.y / screenSize.y * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    texCoord = inTexCoord;
    color = inColor;
    mode = inMode;
    ringInner = inRingInner;
}
