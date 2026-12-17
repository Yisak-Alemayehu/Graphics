// ---------------------------------------------------------------
// ui.h - a tiny user interface: rectangles, text and buttons.
//
// It is "immediate mode": every frame the program describes the whole
// interface again ("a button here, some text there"). A button call
// returns true if it was clicked this frame. Nothing is remembered
// between frames, which keeps the code very simple.
//
// Coordinates are in screen pixels, (0, 0) = TOP-left corner.
// Everything is collected into one list of rectangles and drawn in a
// single call at the end of the frame (render()).
// ---------------------------------------------------------------
#pragma once

#include <string>
#include <vector>

struct Color {
    float r, g, b, a;
};

// The colors of the interface, in one place so the look is consistent.
namespace Theme {
    const Color background   = {0.06f, 0.07f, 0.09f, 1.0f};   // behind everything
    const Color panel        = {0.11f, 0.12f, 0.15f, 1.0f};   // side panels
    const Color card         = {0.15f, 0.16f, 0.20f, 1.0f};   // boxes inside panels
    const Color button       = {0.17f, 0.18f, 0.23f, 1.0f};
    const Color buttonHover  = {0.23f, 0.25f, 0.31f, 1.0f};
    const Color text         = {0.92f, 0.93f, 0.96f, 1.0f};
    const Color textDim      = {0.58f, 0.61f, 0.68f, 1.0f};   // labels, hints
    const Color heading      = {0.45f, 0.48f, 0.56f, 1.0f};   // section titles
}

class UI {
public:
    // Create the shader, font texture and vertex buffer.
    bool init();
    void shutdown();

    // Start a new frame. Mouse position in pixels (top-left origin).
    // mouseDown = the left button is held; mouseClicked = it went down
    // THIS frame.
    void beginFrame(int screenWidth, int screenHeight,
                    float mouseX, float mouseY, bool mouseDown, bool mouseClicked);

    // ---- Drawing (added to this frame's list) ----
    void rect(float x, float y, float w, float h, Color color);
    void rectOutline(float x, float y, float w, float h, float thickness, Color color);
    // A filled circle (thickness = 0) or a ring of the given thickness.
    void circle(float centerX, float centerY, float radius, float thickness, Color color);
    // A straight line from (x0, y0) to (x1, y1), 'thickness' pixels wide.
    void line(float x0, float y0, float x1, float y1, float thickness, Color color);
    // Draw text with its top-left corner at (x, y). scale 2 = 16 px tall letters.
    void text(float x, float y, const std::string& str, int scale, Color color);
    // Like text(), but starts a new line before a word would pass maxWidth.
    // Returns the height used, so the caller knows where to continue.
    float textWrapped(float x, float y, float maxWidth, const std::string& str,
                      int scale, Color color);
    // The height textWrapped() would use, without drawing anything
    // (so a box can be sized to fit the text before the text is drawn).
    float wrappedHeight(float maxWidth, const std::string& str, int scale);
    // Width in pixels of a string at a given scale.
    static float textWidth(const std::string& str, int scale);

    // ---- Interaction ----
    bool isHovered(float x, float y, float w, float h) const;
    // A button with a label on the left and an optional key hint on the
    // right (e.g. "[1]"). 'selected' draws it highlighted with 'accent'.
    // If 'swatch' is given, a small square of that color is drawn before
    // the label (used for the fluid colors). Returns true when clicked.
    bool button(float x, float y, float w, float h, const std::string& label,
                const std::string& keyHint, bool selected, Color accent,
                const Color* swatch = nullptr);

    // A slider: label and valueText on one line, a bar below it.
    // Drag the bar to change 'value' between minValue and maxValue.
    // 'id' must be different for every slider. Returns true while it changes.
    // Total height: SLIDER_H.
    static constexpr float SLIDER_H = 44;
    bool slider(int id, float x, float y, float w, const std::string& label,
                const std::string& valueText, float& value,
                float minValue, float maxValue, Color accent);

    // True while a slider is being dragged (so the app ignores that mouse).
    bool isDraggingSlider() const { return activeSlider >= 0; }

    // Draw everything collected this frame on top of the screen.
    void render();

private:
    // Shared code for textWrapped / wrappedHeight.
    float layoutWrapped(float x, float y, float maxWidth, const std::string& str,
                        int scale, Color color, bool draw);

    // How the fragment shader fills a rectangle (must match ui.frag).
    enum Mode { Solid = 0, Letter = 1, Circle = 2 };

    // Add one rectangle. (u0,v0)-(u1,v1): for letters, the part of the
    // font texture to show; for circles, 0..1 across the rectangle.
    // ringInner: for circles, the inner edge of a ring as a fraction of
    // the radius (0 = filled disc).
    void addQuad(float x, float y, float w, float h,
                 float u0, float v0, float u1, float v1,
                 Color color, Mode mode, float ringInner = 0.0f);

    int screenW = 1, screenH = 1;
    float mouseX = -1, mouseY = -1;
    bool mouseClicked = false;
    bool mouseDown = false;
    int activeSlider = -1;   // id of the slider being dragged, -1 = none

    std::vector<float> vertices;     // this frame's rectangles, 10 floats per corner
    unsigned int shaderProgram = 0;
    unsigned int vao = 0, vbo = 0;
    unsigned int fontTexture = 0;
};
