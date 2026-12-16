// blit.frag - copy an image onto the screen (used to enlarge the
// small ray-traced 3D image to the full view; GL_LINEAR smooths it).
#version 330 core

in vec2 texCoord;
out vec4 fragColor;
uniform sampler2D image;

void main() {
    fragColor = vec4(texture(image, texCoord).rgb, 1.0);
}
