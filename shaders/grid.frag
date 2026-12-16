// grid.frag - fragment shader.
// Runs once per screen pixel. It looks up the color of the grid
// cell under this pixel, and darkens pixels on cell borders so we
// can see the grid lines (only when cells are big enough on screen).
#version 330 core

in vec2 texCoord;            // 0..1 across the window
out vec4 fragColor;          // final pixel color

uniform sampler2D gridColors;   // one color per grid cell
uniform vec2 gridSize;          // grid size in cells, e.g. 256 x 256
uniform vec2 windowSize;        // size of the drawn square, in pixels
uniform bool showGridLines;     // toggled with the G key

void main() {
    vec3 color = texture(gridColors, texCoord).rgb;

    // Position inside the grid, measured in cells (e.g. 12.3 = cell 12).
    vec2 cellPos = texCoord * gridSize;
    // How far we are from the nearest cell edge (0 = on the edge).
    vec2 distToEdge = min(fract(cellPos), 1.0 - fract(cellPos));
    // How many screen pixels one cell covers.
    vec2 pixelsPerCell = windowSize / gridSize;
    // Edge thickness of ~1 pixel, converted to "cells".
    vec2 lineWidth = 1.0 / pixelsPerCell;

    bool onLine = distToEdge.x < lineWidth.x || distToEdge.y < lineWidth.y;
    // Only draw lines if cells are at least 4 pixels wide, otherwise
    // the lines would cover everything.
    if (showGridLines && onLine && min(pixelsPerCell.x, pixelsPerCell.y) >= 4.0) {
        color *= 0.6;
    }

    fragColor = vec4(color, 1.0);
}
