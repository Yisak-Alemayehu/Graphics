// ---------------------------------------------------------------
// panel.h - layout and panel pieces shared by the 2D and 3D apps.
//
// Both apps have the same screen layout (fluid view in the middle, a
// panel on each side) and the same fluid buttons and properties card.
// Keeping those here means one copy of the code, not two.
// ---------------------------------------------------------------
#pragma once

#include "render.h"   // ViewArea
#include "ui.h"

#include <string>

// ---- Layout ---------------------------------------------------
//
// The fluid is a square in the middle (as big as fits), with a panel
// on each side. Panels never get narrower than MIN_PANEL_W, so the
// text always fits; on a small window the fluid shrinks instead.

const int MARGIN = 16;
const int MIN_PANEL_W = 360;
const int MAX_PANEL_W = 440;

// Sizes used inside the panels.
const float PANEL_PAD = 16;   // space between a panel's edge and its contents
const float CARD_PAD = 12;    // space between a card's edge and its text
const float ROW_H = 24;       // one "label  value" row
const float BUTTON_H = 34;
const float BUTTON_GAP = 6;

struct Layout {
    ViewArea fluid;   // where the simulation is drawn
    float panelW;     // width of each side panel
    float leftX;      // left edge of the left panel
    float rightX;     // left edge of the right panel
    float panelY;     // top edge of both panels
    float panelH;     // height of both panels
    bool legendBelow; // true if the space asked for with reserveBelow is free
};

// reserveBelow: pixels to keep free under the fluid view (for the 2D
// color legend). Used only when the screen has spare height; check
// fluid.y + fluid.size + reserveBelow <= screenH - MARGIN to know.
Layout computeLayout(int screenW, int screenH, int reserveBelow = 0);

// ---- Text helpers ---------------------------------------------

// "1.0e-06" is hard to read; print viscosity as "1.0e-6".
std::string formatScientific(float value);
// printf-style formatting of one number, e.g. formatNumber("%.1f C", 20).
std::string formatNumber(const char* format, float value);
// The color of fluid number 'index' (from fluids.h).
Color fluidColor(int index, float alpha = 1.0f);

// A section title like "LIQUIDS". Returns the y below it.
float sectionHeading(UI& ui, float x, float y, const char* title);
// One "label ........ value" row inside a card. Returns the y below it.
float infoRow(UI& ui, float x, float y, float width,
              const std::string& label, const std::string& value);
// Height of a card holding 'rows' info rows (plus extra content height).
float cardHeight(int rows, float extra = 0);

// ---- Shared panel pieces --------------------------------------

// The six fluid buttons in two columns (liquids | gases), starting at
// (x, y). Returns the y below them. If one is clicked, 'clicked' is set
// to its index (otherwise it is left unchanged).
float fluidButtons(UI& ui, float x, float y, float w, int selected, int& clicked);

// The PROPERTIES heading and card for fluid 'index' (real-world
// values). Returns the y below the card.
float propertiesCard(UI& ui, float x, float y, float w, int index);
