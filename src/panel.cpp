// ---------------------------------------------------------------
// panel.cpp - layout and panel pieces shared by the 2D and 3D apps.
// ---------------------------------------------------------------
#include "panel.h"
#include "fluids.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

Layout computeLayout(int screenW, int screenH, int reserveBelow) {
    Layout L;
    int fitHeight = screenH - 2 * MARGIN;
    int fitWidth  = screenW - 2 * (MIN_PANEL_W + 2 * MARGIN);
    L.fluid.size = std::max(64, std::min(fitHeight, fitWidth));
    L.fluid.x = (screenW - L.fluid.size) / 2;
    L.fluid.y = (screenH - L.fluid.size) / 2;
    // If there is enough spare height, move the view up so the space
    // below it is free (the view + that space are centered together).
    int spare = fitHeight - L.fluid.size;
    L.legendBelow = reserveBelow > 0 && spare >= reserveBelow;
    if (L.legendBelow) {
        L.fluid.y = MARGIN + (spare - reserveBelow) / 2;
    }

    // Panels fill the space beside the fluid (up to a maximum width),
    // and sit right next to it.
    L.panelW = std::min((float)MAX_PANEL_W, (float)(L.fluid.x - 2 * MARGIN));
    L.leftX  = L.fluid.x - MARGIN - L.panelW;
    L.rightX = L.fluid.x + L.fluid.size + MARGIN;
    L.panelY = MARGIN;
    L.panelH = screenH - 2 * MARGIN;
    return L;
}

std::string formatScientific(float value) {
    int exponent = (int)std::floor(std::log10(value));
    float mantissa = value / std::pow(10.0f, (float)exponent);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1fe%d", mantissa, exponent);
    return buf;
}

std::string formatNumber(const char* format, float value) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), format, value);
    return buf;
}

Color fluidColor(int index, float alpha) {
    const float* c = FLUID_TYPES[index].color;
    return {c[0], c[1], c[2], alpha};
}

float sectionHeading(UI& ui, float x, float y, const char* title) {
    ui.text(x, y, title, 2, Theme::heading);
    return y + 24;
}

float infoRow(UI& ui, float x, float y, float width,
              const std::string& label, const std::string& value) {
    ui.text(x, y, label, 2, Theme::textDim);
    ui.text(x + width - UI::textWidth(value, 2), y, value, 2, Theme::text);
    return y + ROW_H;
}

float cardHeight(int rows, float extra) {
    return 2 * CARD_PAD + rows * ROW_H - 8 + extra;
}

float fluidButtons(UI& ui, float x, float y, float w, int selected, int& clicked) {
    float halfW = (w - BUTTON_GAP) / 2;
    ui.text(x, y, "LIQUIDS", 2, Theme::heading);
    ui.text(x + halfW + BUTTON_GAP, y, "GASES", 2, Theme::heading);
    y += 24;
    int row[2] = {0, 0};
    for (int i = 0; i < FLUID_TYPE_COUNT; ++i) {
        int column = FLUID_TYPES[i].isGas ? 1 : 0;
        float bx = x + column * (halfW + BUTTON_GAP);
        float by = y + row[column] * (BUTTON_H + BUTTON_GAP);
        row[column]++;
        Color swatch = fluidColor(i);
        if (ui.button(bx, by, halfW, BUTTON_H, FLUID_TYPES[i].name, "",
                      i == selected, swatch, &swatch)) {
            clicked = i;
        }
    }
    return y + 3 * (BUTTON_H + BUTTON_GAP) + 10;
}

float propertiesCard(UI& ui, float x, float y, float w, int index) {
    // The card is sized to fit: 6 rows plus the wrapped description.
    const FluidType& fluid = FLUID_TYPES[index];
    float cx = x + CARD_PAD, cw = w - 2 * CARD_PAD;
    float descriptionH = ui.wrappedHeight(cw, fluid.description, 2);
    y = sectionHeading(ui, x, y, "PROPERTIES");
    ui.rect(x, y, w, cardHeight(6, 10 + descriptionH), Theme::card);
    y += CARD_PAD;
    y = infoRow(ui, cx, y, cw, "Temp", formatNumber("%.0f C", fluid.temperature));
    y = infoRow(ui, cx, y, cw, "Density",
                formatNumber(fluid.density < 10 ? "%.1f kg/m3" : "%.0f kg/m3", fluid.density));
    y = infoRow(ui, cx, y, cw, "Viscosity", formatScientific(fluid.viscosity) + " m2/s");
    y = infoRow(ui, cx, y, cw, "vs water",
                formatNumber("%.0fx", fluid.viscosity / FLUID_TYPES[0].viscosity));
    y = infoRow(ui, cx, y, cw, "Expansion", formatScientific(fluid.expansion) + " /K");
    // Atwood number: + sinks in air, - rises, ~0 neutral.
    float A = atwoodNumber(fluid);
    std::string behaviour = (A > 0.01f)  ? formatNumber("%+.2f sinks", A)
                          : (A < -0.01f) ? formatNumber("%+.2f rises", A)
                                         : "~0 neutral";
    y = infoRow(ui, cx, y, cw, "Atwood A", behaviour);
    y += 2;
    y += ui.textWrapped(cx, y, cw, fluid.description, 2, Theme::textDim);
    return y + CARD_PAD;
}
