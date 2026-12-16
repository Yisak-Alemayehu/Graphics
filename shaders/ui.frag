// ui.frag - fragment shader for the interface.
//  - plain rectangles use their color as-is
//  - letters use the font texture as a stencil: where the letter's
//    pixel is on, show the color; elsewhere fully transparent
//  - circles: measure how far this pixel is from the middle of the
//    rectangle; keep it only inside the circle (or inside the ring)
#version 330 core

in vec2 texCoord;
in vec4 color;
in float mode;
in float ringInner;

uniform sampler2D fontTexture;   // 1 channel: 1 = letter pixel, 0 = empty

out vec4 fragColor;

void main() {
    float alpha = color.a;

    if (mode > 0.5 && mode < 1.5) {
        // Letter
        alpha *= texture(fontTexture, texCoord).r;
    } else if (mode > 1.5) {
        // Circle: distance from the center, 0 = middle, 1 = edge.
        float dist = length(texCoord * 2.0 - 1.0);
        // fwidth = how much 'dist' changes from one pixel to the next;
        // fading over that distance gives smooth (anti-aliased) edges.
        float edge = fwidth(dist);
        alpha *= 1.0 - smoothstep(1.0 - edge, 1.0, dist);              // outside the circle
        if (ringInner > 0.0) {
            alpha *= smoothstep(ringInner - edge, ringInner, dist);    // the hole of a ring
        }
    }
    fragColor = vec4(color.rgb, alpha);
}
