// ---------------------------------------------------------------
// ui.cpp - drawing rectangles and 8x8 bitmap text with OpenGL.
// ---------------------------------------------------------------
#include "ui.h"
#include "render.h"   // readTextFile, loadProgram

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

// The font data lives in font8x8.c (compiled as C, see that file).
// font8x8_basic[c][row] = one row of character c; bit 0 = leftmost pixel.
extern "C" char font8x8_basic[128][8];

// The font texture is a grid of 16 x 8 characters, each 8 x 8 pixels:
// a 128 x 64 pixel image holding all 128 characters.
const int FONT_COLS = 16;
const int FONT_ROWS = 8;
const int ATLAS_W = FONT_COLS * 8;   // 128
const int ATLAS_H = FONT_ROWS * 8;   // 64

// Distance from one letter to the next, in font pixels. The letters are
// drawn in an 8 x 8 box but use only 7 columns, so stepping 7 pixels
// fits more text on a line without the letters touching.
const int CHAR_ADVANCE = 7;

bool UI::init() {
    shaderProgram = loadProgram("ui.vert", "ui.frag");
    if (!shaderProgram) return false;

    // ---- Build the font texture from the font bits ----
    std::vector<unsigned char> atlas(ATLAS_W * ATLAS_H, 0);
    for (int c = 0; c < 128; ++c) {
        int cellX = (c % FONT_COLS) * 8;   // where this character goes in the atlas
        int cellY = (c / FONT_COLS) * 8;
        for (int row = 0; row < 8; ++row) {
            unsigned char bits = (unsigned char)font8x8_basic[c][row];
            for (int col = 0; col < 8; ++col) {
                bool on = (bits >> col) & 1;   // bit 0 is the leftmost pixel
                atlas[(cellY + row) * ATLAS_W + (cellX + col)] = on ? 255 : 0;
            }
        }
    }
    glGenTextures(1, &fontTexture);
    glBindTexture(GL_TEXTURE_2D, fontTexture);
    // GL_NEAREST keeps the pixel letters sharp when scaled up.
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    // One channel (red) per pixel: 255 = letter, 0 = empty.
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, ATLAS_W, ATLAS_H, 0, GL_RED, GL_UNSIGNED_BYTE, atlas.data());

    // ---- Vertex buffer, refilled every frame ----
    // Each corner: x, y (pixels), u, v (texture/shape coords), r, g, b, a,
    // mode (solid / letter / circle), ringInner.
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    const int stride = 10 * sizeof(float);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, (void*)0);                    // position
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, (void*)(2 * sizeof(float)));  // tex coord
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, (void*)(4 * sizeof(float)));  // color
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, stride, (void*)(8 * sizeof(float)));  // mode
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, stride, (void*)(9 * sizeof(float)));  // ringInner
    for (int i = 0; i < 5; ++i) glEnableVertexAttribArray(i);
    glBindVertexArray(0);
    return true;
}

void UI::shutdown() {
    glDeleteTextures(1, &fontTexture);
    glDeleteBuffers(1, &vbo);
    glDeleteVertexArrays(1, &vao);
    glDeleteProgram(shaderProgram);
}

void UI::beginFrame(int screenWidth, int screenHeight,
                    float mx, float my, bool down, bool clicked) {
    screenW = screenWidth;
    screenH = screenHeight;
    mouseX = mx;
    mouseY = my;
    mouseDown = down;
    mouseClicked = clicked;
    if (!mouseDown) activeSlider = -1;   // releasing the button lets go of a slider
    vertices.clear();
}

void UI::addQuad(float x, float y, float w, float h,
                 float u0, float v0, float u1, float v1,
                 Color c, Mode mode, float ringInner) {
    float m = (float)mode;
    // Two triangles: (top-left, top-right, bottom-right), (top-left, bottom-right, bottom-left).
    const float corners[6][4] = {
        {x,     y,     u0, v0}, {x + w, y,     u1, v0}, {x + w, y + h, u1, v1},
        {x,     y,     u0, v0}, {x + w, y + h, u1, v1}, {x,     y + h, u0, v1},
    };
    for (const auto& p : corners) {
        vertices.insert(vertices.end(), {p[0], p[1], p[2], p[3], c.r, c.g, c.b, c.a, m, ringInner});
    }
}

void UI::rect(float x, float y, float w, float h, Color color) {
    addQuad(x, y, w, h, 0, 0, 0, 0, color, Solid);
}

void UI::circle(float cx, float cy, float radius, float thickness, Color color) {
    float inner = (thickness > 0.0f) ? std::max(0.0f, 1.0f - thickness / radius) : 0.0f;
    addQuad(cx - radius, cy - radius, 2 * radius, 2 * radius, 0, 0, 1, 1, color, Circle, inner);
}

void UI::line(float x0, float y0, float x1, float y1, float thickness, Color c) {
    // A line is a thin rectangle turned to point from start to end.
    // (nx, ny) = direction across the line, half the thickness long.
    float dx = x1 - x0, dy = y1 - y0;
    float length = std::sqrt(dx * dx + dy * dy);
    if (length < 1e-4f) return;
    float nx = -dy / length * thickness * 0.5f;
    float ny =  dx / length * thickness * 0.5f;
    const float corners[6][2] = {
        {x0 + nx, y0 + ny}, {x1 + nx, y1 + ny}, {x1 - nx, y1 - ny},
        {x0 + nx, y0 + ny}, {x1 - nx, y1 - ny}, {x0 - nx, y0 - ny},
    };
    for (const auto& p : corners) {
        vertices.insert(vertices.end(), {p[0], p[1], 0.0f, 0.0f, c.r, c.g, c.b, c.a, (float)Solid, 0.0f});
    }
}

void UI::rectOutline(float x, float y, float w, float h, float t, Color color) {
    rect(x, y, w, t, color);             // top
    rect(x, y + h - t, w, t, color);     // bottom
    rect(x, y, t, h, color);             // left
    rect(x + w - t, y, t, h, color);     // right
}

float UI::textWidth(const std::string& str, int scale) {
    return (float)(str.size() * CHAR_ADVANCE * scale);
}

void UI::text(float x, float y, const std::string& str, int scale, Color color) {
    float size = 8.0f * scale;
    for (char ch : str) {
        int c = (unsigned char)ch;
        if (c >= 128) c = '?';
        if (c != ' ') {
            // Where this character sits in the font texture (0..1 coordinates).
            float u0 = (float)((c % FONT_COLS) * 8) / ATLAS_W;
            float v0 = (float)((c / FONT_COLS) * 8) / ATLAS_H;
            float u1 = u0 + 8.0f / ATLAS_W;
            float v1 = v0 + 8.0f / ATLAS_H;
            addQuad(x, y, size, size, u0, v0, u1, v1, color, Letter);
        }
        x += CHAR_ADVANCE * scale;
    }
}

float UI::textWrapped(float x, float y, float maxWidth, const std::string& str,
                      int scale, Color color) {
    return layoutWrapped(x, y, maxWidth, str, scale, color, true);
}

float UI::wrappedHeight(float maxWidth, const std::string& str, int scale) {
    return layoutWrapped(0, 0, maxWidth, str, scale, Theme::text, false);
}

float UI::layoutWrapped(float x, float y, float maxWidth, const std::string& str,
                        int scale, Color color, bool draw) {
    float lineHeight = 8.0f * scale + 4.0f;
    std::string line, word;
    float startY = y;
    // Walk through the words; when the next word doesn't fit, finish the line.
    for (size_t i = 0; i <= str.size(); ++i) {
        if (i == str.size() || str[i] == ' ') {
            std::string candidate = line.empty() ? word : line + " " + word;
            if (textWidth(candidate, scale) > maxWidth && !line.empty()) {
                if (draw) text(x, y, line, scale, color);
                y += lineHeight;
                line = word;
            } else {
                line = candidate;
            }
            word.clear();
        } else {
            word += str[i];
        }
    }
    if (!line.empty()) {
        if (draw) text(x, y, line, scale, color);
        y += lineHeight;
    }
    return y - startY;
}

bool UI::isHovered(float x, float y, float w, float h) const {
    return mouseX >= x && mouseX < x + w && mouseY >= y && mouseY < y + h;
}

bool UI::button(float x, float y, float w, float h, const std::string& label,
                const std::string& keyHint, bool selected, Color accent,
                const Color* swatch) {
    bool hovered = isHovered(x, y, w, h);

    // Background: accent-tinted when selected, lighter when the mouse is over it.
    Color bg = hovered ? Theme::buttonHover : Theme::button;
    if (selected) {
        bg = {accent.r * 0.30f + 0.08f, accent.g * 0.30f + 0.08f, accent.b * 0.30f + 0.10f, 1.0f};
    }
    rect(x, y, w, h, bg);
    if (selected) {
        rect(x, y, 4, h, accent);                     // colored bar on the left edge
        rectOutline(x, y, w, h, 1, {accent.r, accent.g, accent.b, 0.6f});
    }

    // Optional color swatch, then the label (vertically centered),
    // then the key hint on the right.
    float textY = y + (h - 16) / 2;
    float labelX = x + 16;
    if (swatch) {
        rect(labelX, y + (h - 14) / 2, 14, 14, *swatch);
        labelX += 24;
    }
    text(labelX, textY, label, 2, Theme::text);
    if (!keyHint.empty()) {
        text(x + w - 12 - textWidth(keyHint, 2), textY, keyHint, 2, Theme::textDim);
    }

    return hovered && mouseClicked;
}

bool UI::slider(int id, float x, float y, float w, const std::string& label,
                const std::string& valueText, float& value,
                float minValue, float maxValue, Color accent) {
    // Text line.
    text(x, y, label, 2, Theme::textDim);
    text(x + w - textWidth(valueText, 2), y, valueText, 2, Theme::text);

    // The bar, and a knob at the current value.
    float barY = y + 28;
    float knobR = 8;
    float barX = x + knobR, barW = w - 2 * knobR;   // room for the knob at both ends
    float t = (value - minValue) / (maxValue - minValue);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    rect(barX, barY - 3, barW, 6, Theme::button);
    rect(barX, barY - 3, barW * t, 6, accent);

    // Start dragging when clicked on the bar area; keep dragging while held.
    if (mouseClicked && isHovered(x, barY - 12, w, 24)) activeSlider = id;
    bool dragging = (activeSlider == id);
    circle(barX + barW * t, barY, knobR, 0,
           dragging || isHovered(x, barY - 12, w, 24) ? Theme::text : Color{0.8f, 0.82f, 0.86f, 1.0f});

    if (dragging) {
        float newT = (mouseX - barX) / barW;
        newT = newT < 0 ? 0 : (newT > 1 ? 1 : newT);
        float newValue = minValue + newT * (maxValue - minValue);
        if (newValue != value) {
            value = newValue;
            return true;
        }
    }
    return false;
}

void UI::render() {
    if (vertices.empty()) return;

    // Transparent colors (alpha < 1) are mixed with what's already drawn.
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glViewport(0, 0, screenW, screenH);

    glUseProgram(shaderProgram);
    glUniform2f(glGetUniformLocation(shaderProgram, "screenSize"), (float)screenW, (float)screenH);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, fontTexture);
    glUniform1i(glGetUniformLocation(shaderProgram, "fontTexture"), 0);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    // GL_STREAM_DRAW: the data changes every frame.
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, (int)(vertices.size() / 10));
    glBindVertexArray(0);

    glDisable(GL_BLEND);
}
