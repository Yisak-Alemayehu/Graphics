// ---------------------------------------------------------------
// render.h - everything that draws to the screen.
//
// Idea: the simulation lives on the CPU as a grid of numbers.
// Each frame we turn that grid into colors, upload the colors to
// the GPU as a texture (an image), and draw one rectangle that
// covers the window with that image on it.
// ---------------------------------------------------------------
#pragma once

#include "fluid.h"

#include <string>
#include <vector>

// A square area of the window, in pixels, measured from the TOP-left
// corner (like the mouse and the UI). The fluid is drawn in one.
struct ViewArea {
    int x;      // left edge
    int y;      // top edge
    int size;   // width = height
};

class Renderer {
public:
    // Create the GPU objects (shader, rectangle, texture).
    // gridWidth/gridHeight = size of the simulation grid in cells.
    // Returns false if something went wrong (error is printed).
    bool init(int gridWidth, int gridHeight);

    // Copy a grid of colors to the GPU.
    // rgb holds 3 floats (red, green, blue, each 0..1) per cell,
    // row by row, starting at the BOTTOM-left cell.
    void uploadGrid(const std::vector<float>& rgb);

    // Clear the whole window, then draw the grid inside 'area'.
    void draw(int windowWidth, int windowHeight, const ViewArea& area);

    // Free the GPU objects.
    void shutdown();

    // Draw thin lines between cells (only visible when cells are big).
    bool showGridLines = false;

private:
    int gridW = 0;
    int gridH = 0;

    unsigned int shaderProgram = 0;  // the compiled vertex+fragment shader
    unsigned int vao = 0;            // describes our rectangle's vertex layout
    unsigned int vbo = 0;            // holds the rectangle's corner positions
    unsigned int gridTexture = 0;    // the grid colors, as an image on the GPU
};

// Turn the simulation into a color for every cell (3 floats per cell).
//  - concentration 0 = background air (dark), 1 = the chosen fluid's color
//  - temperature adds a glow: red where it is hot, blue where it is cold
//  - solid (obstacle) cells are grey
void makeFluidColors(const Field2D& concentration, const Field2D& temperature,
                     const std::vector<unsigned char>& solid,
                     const float fluidColor[3], float roomTemperature,
                     std::vector<float>& rgb);

// Save what was just drawn (before swapping buffers) as a PNG image.
// Returns true on success.
bool saveScreenshot(const std::string& path, int width, int height);

// Helper: load a vertex + fragment shader pair from the shaders/ folder
// and link them into a program. Returns 0 on failure (error printed).
unsigned int loadProgram(const char* vertFile, const char* fragFile);
