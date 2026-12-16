// ---------------------------------------------------------------
// main.cpp - Fluid Lab: the application (window, layout, input, loop).
//
// Screen layout:
//   [ left panel: choose fluid + its properties ] [ fluid ] [ right panel: controls + stats ]
//
// Controls:
//   Click a fluid button, or keys 1-6 = choose fluid
//   Tools (click a tool button, or the key):
//     Stir/Pour [Q]: left drag = pour the fluid, right drag = stir only
//     Heater [W], Cooler [E]: left click = place, right click = remove
//     Obstacle [O]: left drag = draw a solid, right drag = erase
//     Fan [F]: drag to aim, release to place; right click = remove
//   Sliders: gravity, fan/wind speed. Buttons: no-slip / free-slip walls.
//   Space = pause, R = reset, G = grid lines, T = wind tunnel,
//   V = vorticity confinement, N = switch wall type, C = clear all tools,
//   P = screenshot, F11 = fullscreen, Esc = quit
//
// Command line options:
//   --windowed             start in a window instead of fullscreen
//   --fluid N              start with fluid N (1-6)
//   --screenshot FILE.png  save one frame to FILE.png and quit
//                          (the mouse is ignored, so nothing can change the picture)
// ---------------------------------------------------------------

// glad must be included before GLFW. Defining GLAD_GL_IMPLEMENTATION in
// exactly ONE .cpp file puts the loader's code here (it is header-only).
#define GLAD_GL_IMPLEMENTATION
#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include "fluid.h"
#include "fluids.h"
#include "render.h"
#include "ui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

// ---- Settings -------------------------------------------------

// Size of the simulation grid in cells (the outer ring is the wall).
const int GRID_W = 256;
const int GRID_H = 256;

// Simulated time per frame, in seconds. A fixed step keeps the
// simulation behaving the same no matter how fast the computer is.
const float SIM_DT = 1.0f / 60.0f;

// Mouse "spoon" settings.
const float SPLAT_RADIUS = 6.0f;    // cells
const float POUR_PER_FRAME = 1.0f;  // fluid added at the center per frame (1 = fills the cell)

// Liquids start as a pool filling this fraction of the box.
const float POOL_FRACTION = 0.35f;

// Heater and cooler tools.
const float HEATER_TEMPERATURE = 90.0f;   // degrees C
const float COOLER_TEMPERATURE = 5.0f;    // degrees C
const float HEAT_SOURCE_RADIUS = 10.0f;   // cells
const int MAX_HEAT_SOURCES = 12;

// Fan tool and wind tunnel.
const float FAN_RADIUS = 10.0f;           // cells
const int MAX_FANS = 8;
const float MAX_FAN_SPEED = 3.0f;         // m/s (slider range)

// Obstacle tool.
const float OBSTACLE_BRUSH = 4.0f;          // cells: radius of the drawing brush
const float ROUND_OBSTACLE_RADIUS = 12.0f;  // cells: the ready-made round obstacle

// Gravity slider range, in multiples of Earth's gravity.
const float MAX_GRAVITY = 2.0f;

// Vorticity confinement strength (chosen by testing: stronger turns
// the extra detail into noise).
const float VORTICITY_STRENGTH = 10.0f;

// Window size when not fullscreen.
const int WINDOWED_W = 1500;
const int WINDOWED_H = 860;

// Colors used for the tools.
const Color HEATER_COLOR   = {1.0f, 0.35f, 0.15f, 1.0f};
const Color COOLER_COLOR   = {0.3f, 0.7f, 1.0f, 1.0f};
const Color FAN_COLOR      = {0.75f, 1.0f, 0.55f, 1.0f};
const Color OBSTACLE_COLOR = {0.62f, 0.64f, 0.68f, 1.0f};

// ---- Application state ----------------------------------------

// What the mouse does inside the fluid.
enum class Tool { Stir, Heater, Cooler, Obstacle, Fan };

// Everything the input code and the panels need to read or change.
struct AppState {
    FluidSim sim;
    Renderer renderer;
    UI ui;

    bool paused = false;
    int fluidIndex = 0;          // which entry of FLUID_TYPES is selected
    Tool tool = Tool::Stir;      // what the mouse does in the fluid
    bool showHint = true;        // "drag to stir" message, until the first stroke
    bool wantFullscreenToggle = false;
    bool wantScreenshot = false;

    // Environment (set with the sliders in the left panel).
    float gravityScale = 1.0f;   // 1 = Earth's gravity
    float fanSpeedReal = 1.0f;   // m/s, for fans and the wind tunnel

    // Mouse stroke: only act if the drag STARTED inside the fluid, so
    // clicking a button never splashes fluid.
    bool strokeActive = false;
    float lastMouseGridX = 0, lastMouseGridY = 0;
    bool leftWasDown = false, rightWasDown = false;
    float mouseScreenX = 0, mouseScreenY = 0;   // pixels, for drawing tool previews
    float mouseGridX = 0, mouseGridY = 0;       // cells

    // Fan being placed: where the drag started (in cells).
    bool fanDragActive = false;
    float fanStartX = 0, fanStartY = 0;

    // Numbers shown in the stats panel (updated twice a second).
    float shownFps = 0;
    float shownSimMs = 0;
    float shownAvgTemp = ROOM_TEMPERATURE;
    float shownMaxTemp = ROOM_TEMPERATURE;
    float shownMinTemp = ROOM_TEMPERATURE;
};

// Start over: still air at room temperature, plus a pool at the
// bottom if the chosen fluid is a liquid. Tools (heaters, coolers,
// fans, obstacles) are kept, so you can compare fluids in the same setup.
static void resetSimulation(AppState& app) {
    app.sim.reset();
    if (!FLUID_TYPES[app.fluidIndex].isGas) {
        app.sim.fillBottom(POOL_FRACTION);
    }
    app.showHint = true;
}

// Hand the slider values (real units) to the simulation (sim units).
static void applyEnvironment(AppState& app) {
    app.sim.gravity  = accelerationToSim(GRAVITY_REAL * app.gravityScale, GRID_W);
    app.sim.fanSpeed = speedToSim(app.fanSpeedReal, GRID_W);
}

// Switch to another fluid: convert its REAL properties into simulation
// units (see fluids.h) and hand them to the simulation. Then start
// over, so every fluid starts from the same calm state - a fair test.
static void selectFluid(AppState& app, int index) {
    app.fluidIndex = index;
    const FluidType& fluid = FLUID_TYPES[index];
    FluidSim& sim = app.sim;
    sim.atwood             = atwoodNumber(fluid);
    sim.expansionFluid     = fluid.expansion;
    sim.expansionAir       = GAS_EXPANSION;
    sim.viscosityFluid     = viscosityToSim(fluid.viscosity, GRID_W);
    sim.viscosityAir       = viscosityToSim(AIR_VISCOSITY, GRID_W);
    sim.ambientTemperature = ROOM_TEMPERATURE;
    sim.streaksInWind      = fluid.isGas;   // smoke lines in the wind tunnel
    applyEnvironment(app);
    resetSimulation(app);
}

// Remove every heater, cooler, fan and obstacle.
static void clearAllTools(AppState& app) {
    app.sim.heatSources.clear();
    app.sim.fans.clear();
    app.sim.clearObstacles();
}

// ---- Tools: placing and removing ------------------------------

static void placeHeatSource(AppState& app, float x, float y, float temperature) {
    if ((int)app.sim.heatSources.size() >= MAX_HEAT_SOURCES) return;
    app.sim.heatSources.push_back({x, y, HEAT_SOURCE_RADIUS, temperature});
}

// Index of the item closest to (x, y) within 1.5 radii, or -1.
template <typename Item>
static int findClosest(const std::vector<Item>& items, float x, float y) {
    int closest = -1;
    float closestDistance = 1e9f;
    for (int i = 0; i < (int)items.size(); ++i) {
        float d = std::hypot(items[i].x - x, items[i].y - y);
        if (d < items[i].radius * 1.5f && d < closestDistance) {
            closest = i;
            closestDistance = d;
        }
    }
    return closest;
}

static void placeFan(AppState& app, float x, float y, float dirX, float dirY) {
    if ((int)app.sim.fans.size() >= MAX_FANS) return;
    float length = std::hypot(dirX, dirY);
    if (length < 2.0f) { dirX = 1.0f; dirY = 0.0f; length = 1.0f; }   // just a click: blow right
    app.sim.fans.push_back({x, y, dirX / length, dirY / length, FAN_RADIUS});
}

static void addRoundObstacle(AppState& app) {
    // In the left part of the box, so a wake has room to form behind it.
    app.sim.paintSolid(GRID_W * 0.25f, GRID_H * 0.5f, ROUND_OBSTACLE_RADIUS, true);
}

static const char* toolName(Tool tool) {
    switch (tool) {
        case Tool::Stir:     return "Stir / Pour";
        case Tool::Heater:   return "Heater";
        case Tool::Cooler:   return "Cooler";
        case Tool::Obstacle: return "Obstacle";
        case Tool::Fan:      return "Fan";
    }
    return "";
}

static Color toolColor(Tool tool, Color fluidAccent) {
    switch (tool) {
        case Tool::Heater:   return HEATER_COLOR;
        case Tool::Cooler:   return COOLER_COLOR;
        case Tool::Obstacle: return OBSTACLE_COLOR;
        case Tool::Fan:      return FAN_COLOR;
        default:             return fluidAccent;
    }
}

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
};

static Layout computeLayout(int screenW, int screenH) {
    Layout L;
    int fitHeight = screenH - 2 * MARGIN;
    int fitWidth  = screenW - 2 * (MIN_PANEL_W + 2 * MARGIN);
    L.fluid.size = std::max(64, std::min(fitHeight, fitWidth));
    L.fluid.x = (screenW - L.fluid.size) / 2;
    L.fluid.y = (screenH - L.fluid.size) / 2;

    // Panels fill the space beside the fluid (up to a maximum width),
    // and sit right next to it.
    L.panelW = std::min((float)MAX_PANEL_W, (float)(L.fluid.x - 2 * MARGIN));
    L.leftX  = L.fluid.x - MARGIN - L.panelW;
    L.rightX = L.fluid.x + L.fluid.size + MARGIN;
    L.panelY = MARGIN;
    L.panelH = screenH - 2 * MARGIN;
    return L;
}

// Grid cells <-> screen pixels inside the fluid square.
static float gridToScreenX(const ViewArea& f, float gx) { return f.x + gx / GRID_W * f.size; }
static float gridToScreenY(const ViewArea& f, float gy) { return f.y + (1.0f - gy / GRID_H) * f.size; }

// ---- Small text helpers ---------------------------------------

// "1.0e-06" is hard to read; print viscosity as "1.0e-6".
static std::string formatScientific(float value) {
    int exponent = (int)std::floor(std::log10(value));
    float mantissa = value / std::pow(10.0f, (float)exponent);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1fe%d", mantissa, exponent);
    return buf;
}

static std::string formatNumber(const char* format, float value) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), format, value);
    return buf;
}

static Color fluidColor(int index, float alpha = 1.0f) {
    const float* c = FLUID_TYPES[index].color;
    return {c[0], c[1], c[2], alpha};
}

// A section title like "LIQUIDS". Returns the y below it.
static float sectionHeading(UI& ui, float x, float y, const char* title) {
    ui.text(x, y, title, 2, Theme::heading);
    return y + 24;
}

// One "label ........ value" row inside a card. Returns the y below it.
static float infoRow(UI& ui, float x, float y, float width,
                     const std::string& label, const std::string& value) {
    ui.text(x, y, label, 2, Theme::textDim);
    ui.text(x + width - UI::textWidth(value, 2), y, value, 2, Theme::text);
    return y + ROW_H;
}

// Height of a card holding 'rows' info rows (plus extra content height).
static float cardHeight(int rows, float extra = 0) {
    return 2 * CARD_PAD + rows * ROW_H - 8 + extra;
}

// ---- The panels -----------------------------------------------

static void buildLeftPanel(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    ui.rect(L.leftX, L.panelY, L.panelW, L.panelH, Theme::panel);

    float x = L.leftX + PANEL_PAD;
    float w = L.panelW - 2 * PANEL_PAD;
    float y = L.panelY + PANEL_PAD;
    float halfW = (w - BUTTON_GAP) / 2;      // width of a half-width button
    Color accent = fluidColor(app.fluidIndex);

    // Title, in the current fluid's color.
    ui.text(x, y, "FLUID LAB", 3, accent);
    y += 30;
    ui.text(x, y, "2D fluid simulator", 2, Theme::textDim);
    y += 34;

    // Fluid buttons: liquids on the left, gases on the right.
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
                      i == app.fluidIndex, swatch, &swatch)) {
            selectFluid(app, i);
        }
    }
    y += 3 * (BUTTON_H + BUTTON_GAP) + 10;

    // Properties card for the selected fluid (real-world values).
    // The card is sized to fit: 6 rows plus the wrapped description.
    const FluidType& fluid = FLUID_TYPES[app.fluidIndex];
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
    y += CARD_PAD + 10;

    // Environment: gravity, fan/wind speed, wall type.
    y = sectionHeading(ui, x, y, "ENVIRONMENT");
    std::string gravityText = (app.gravityScale < 0.005f)
        ? std::string("off")
        : formatNumber("%.1fg ", app.gravityScale) + formatNumber("%.1f m/s2", GRAVITY_REAL * app.gravityScale);
    if (ui.slider(1, x, y, w, "Gravity", gravityText, app.gravityScale, 0.0f, MAX_GRAVITY, accent)) {
        applyEnvironment(app);
    }
    y += UI::SLIDER_H;
    if (ui.slider(2, x, y, w, "Fan / wind", formatNumber("%.2f m/s", app.fanSpeedReal),
                  app.fanSpeedReal, 0.0f, MAX_FAN_SPEED, FAN_COLOR)) {
        applyEnvironment(app);
    }
    y += UI::SLIDER_H;
    // Wall type: two buttons, the active one highlighted.
    if (ui.button(x, y, halfW, BUTTON_H, "No-slip", "", app.sim.noSlip, accent)) {
        app.sim.noSlip = true;
    }
    if (ui.button(x + halfW + BUTTON_GAP, y, halfW, BUTTON_H, "Free-slip", "", !app.sim.noSlip, accent)) {
        app.sim.noSlip = false;
    }
}

static void buildRightPanel(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    ui.rect(L.rightX, L.panelY, L.panelW, L.panelH, Theme::panel);

    float x = L.rightX + PANEL_PAD;
    float w = L.panelW - 2 * PANEL_PAD;
    float y = L.panelY + PANEL_PAD;
    float cx = x + CARD_PAD, cw = w - 2 * CARD_PAD;   // inside a card
    float halfW = (w - BUTTON_GAP) / 2;
    float right = x + halfW + BUTTON_GAP;              // x of the right column
    Color accent = fluidColor(app.fluidIndex);

    // Simulation buttons, two per row. Switches are highlighted when on.
    y = sectionHeading(ui, x, y, "SIMULATION");
    if (ui.button(x, y, halfW, BUTTON_H, "Pause", "", app.paused, accent)) app.paused = !app.paused;
    if (ui.button(right, y, halfW, BUTTON_H, "Reset", "", false, accent)) resetSimulation(app);
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, halfW, BUTTON_H, "Grid", "", app.renderer.showGridLines, accent)) {
        app.renderer.showGridLines = !app.renderer.showGridLines;
    }
    if (ui.button(right, y, halfW, BUTTON_H, "Tunnel", "", app.sim.windTunnel, FAN_COLOR)) {
        app.sim.windTunnel = !app.sim.windTunnel;
    }
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, halfW, BUTTON_H, "Vorticity", "", app.sim.vorticityConfinement, accent)) {
        app.sim.vorticityConfinement = !app.sim.vorticityConfinement;
    }
    if (ui.button(right, y, halfW, BUTTON_H, "Clear all", "", false, accent)) clearAllTools(app);
    y += BUTTON_H + BUTTON_GAP + 10;

    // Tools: what the mouse does in the fluid.
    y = sectionHeading(ui, x, y, "TOOLS");
    const Tool tools[] = {Tool::Stir, Tool::Heater, Tool::Cooler, Tool::Obstacle, Tool::Fan};
    const char* toolKeys[] = {"[Q]", "[W]", "[E]", "[O]", "[F]"};
    for (int i = 0; i < 5; ++i) {
        Tool t = tools[i];
        Color swatch = toolColor(t, accent);
        if (ui.button(x, y, w, BUTTON_H, toolName(t), toolKeys[i], app.tool == t, swatch, &swatch)) {
            app.tool = t;
        }
        y += BUTTON_H + BUTTON_GAP;
    }

    // What the selected tool does (plus extra buttons for some tools).
    std::string help;
    switch (app.tool) {
        case Tool::Stir:
            help = std::string("Left drag: pour ") + FLUID_TYPES[app.fluidIndex].name + ". Right drag: stir only.";
            break;
        case Tool::Heater:
            help = formatNumber("Click: place a heater (%.0f C). Right-click: remove.", HEATER_TEMPERATURE);
            break;
        case Tool::Cooler:
            help = formatNumber("Click: place a cooler (%.0f C). Right-click: remove.", COOLER_TEMPERATURE);
            break;
        case Tool::Obstacle:
            help = "Left drag: draw a solid. Right drag: erase.";
            break;
        case Tool::Fan:
            help = "Drag to aim, release to place. Right-click: remove.";
            break;
    }
    y += 2;
    y += ui.textWrapped(x, y, w, help, 2, Theme::textDim);
    if (app.tool == Tool::Obstacle) {
        y += 4;
        if (ui.button(x, y, w, BUTTON_H, "Add round obstacle", "", false, accent)) addRoundObstacle(app);
        y += BUTTON_H;
    }
    y += 12;

    // Live numbers.
    y = sectionHeading(ui, x, y, "STATS");
    ui.rect(x, y, w, cardHeight(5), Theme::card);
    float cardBottom = y + cardHeight(5);
    y += CARD_PAD;
    y = infoRow(ui, cx, y, cw, "FPS", formatNumber("%.0f", app.shownFps));
    y = infoRow(ui, cx, y, cw, "Step time", formatNumber("%.1f ms", app.shownSimMs));
    y = infoRow(ui, cx, y, cw, "Sub-steps", std::to_string(app.sim.lastSubsteps));
    y = infoRow(ui, cx, y, cw, "Avg temp", formatNumber("%.1f C", app.shownAvgTemp));
    infoRow(ui, cx, y, cw, "Min / max",
            formatNumber("%.0f", app.shownMinTemp) + formatNumber(" / %.0f C", app.shownMaxTemp));

    // Other keys, at the bottom - only if there is room (fullscreen).
    const std::string footer = "F11 fullscreen, P screenshot, Esc quit";
    float footerH = ui.wrappedHeight(w, footer, 2);
    float footerY = L.panelY + L.panelH - PANEL_PAD - footerH;
    if (footerY > cardBottom + 10) ui.textWrapped(x, footerY, w, footer, 2, Theme::heading);
}

// A fan drawn as a ring with a row of growing dots pointing where it blows.
static void drawFan(UI& ui, float sx, float sy, float radiusPixels,
                    float dirX, float dirY, Color c) {
    ui.circle(sx, sy, radiusPixels, 0, {c.r, c.g, c.b, 0.15f});
    ui.circle(sx, sy, radiusPixels, 2, c);
    for (int i = 1; i <= 5; ++i) {
        float t = i / 5.0f * 1.7f * radiusPixels;
        // Screen y points down, grid y points up: flip dirY.
        ui.circle(sx + dirX * t, sy - dirY * t, 1.5f + i * 0.7f, 0, c);
    }
}

// Things drawn on top of the fluid itself: border, tools, hints, banners.
static void buildFluidOverlay(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    const ViewArea& f = L.fluid;
    ui.rectOutline(f.x - 2, f.y - 2, f.size + 4, f.size + 4, 2, fluidColor(app.fluidIndex, 0.5f));
    float cellPixels = (float)f.size / GRID_W;   // screen pixels per grid cell

    // Wind tunnel: arrows along the inlet (left) side.
    if (app.sim.windTunnel) {
        for (float sy = f.y + 20; sy < f.y + f.size - 10; sy += 48) {
            ui.text(f.x + 4, sy, ">", 2, {FAN_COLOR.r, FAN_COLOR.g, FAN_COLOR.b, 0.7f});
        }
    }

    // Heaters and coolers: a soft disc plus a ring, red or blue.
    for (const HeatSource& source : app.sim.heatSources) {
        bool heater = source.temperature > ROOM_TEMPERATURE;
        Color c = heater ? HEATER_COLOR : COOLER_COLOR;
        float sx = gridToScreenX(f, source.x), sy = gridToScreenY(f, source.y);
        float r = source.radius * cellPixels;
        ui.circle(sx, sy, r, 0, {c.r, c.g, c.b, 0.18f});
        ui.circle(sx, sy, r, 2, c);
        ui.text(sx - 7, sy - 8, heater ? "H" : "C", 2, c);
    }

    // Fans.
    for (const Fan& fan : app.sim.fans) {
        drawFan(ui, gridToScreenX(f, fan.x), gridToScreenY(f, fan.y),
                fan.radius * cellPixels, fan.dirX, fan.dirY, FAN_COLOR);
    }

    // Previews under the mouse.
    bool mouseInFluid = ui.isHovered(f.x, f.y, f.size, f.size);
    float mx = app.mouseScreenX, my = app.mouseScreenY;
    if (app.tool == Tool::Fan && app.fanDragActive) {
        float dx = app.mouseGridX - app.fanStartX, dy = app.mouseGridY - app.fanStartY;
        float length = std::hypot(dx, dy);
        if (length < 2.0f) { dx = 1; dy = 0; length = 1; }
        drawFan(ui, gridToScreenX(f, app.fanStartX), gridToScreenY(f, app.fanStartY),
                FAN_RADIUS * cellPixels, dx / length, dy / length, {FAN_COLOR.r, FAN_COLOR.g, FAN_COLOR.b, 0.6f});
    } else if (mouseInFluid && app.tool != Tool::Stir) {
        Color c = toolColor(app.tool, Theme::text);
        float r = (app.tool == Tool::Obstacle) ? OBSTACLE_BRUSH
                : (app.tool == Tool::Fan) ? FAN_RADIUS : HEAT_SOURCE_RADIUS;
        ui.circle(mx, my, r * cellPixels, 2, {c.r, c.g, c.b, 0.5f});
    }

    if (app.showHint) {
        const char* fluidName = FLUID_TYPES[app.fluidIndex].name;
        std::string line1, line2;
        switch (app.tool) {
            case Tool::Stir:
                line1 = std::string("Drag to pour ") + fluidName;
                line2 = "Left = pour   Right = stir only";
                break;
            case Tool::Heater:
            case Tool::Cooler:
                line1 = std::string("Click to place a ") + (app.tool == Tool::Heater ? "heater" : "cooler");
                line2 = "Right-click on one to remove it";
                break;
            case Tool::Obstacle:
                line1 = "Drag to draw a solid obstacle";
                line2 = "Right-drag to erase";
                break;
            case Tool::Fan:
                line1 = "Drag to aim a fan, release to place";
                line2 = "Right-click on one to remove it";
                break;
        }
        float cy = f.y + f.size / 2.0f - 20;
        ui.text(f.x + (f.size - UI::textWidth(line1, 2)) / 2, cy, line1, 2, Theme::text);
        ui.text(f.x + (f.size - UI::textWidth(line2, 2)) / 2, cy + 26, line2, 2, Theme::textDim);
    }

    if (app.paused) {
        const std::string msg = "PAUSED - press Space";
        float w = UI::textWidth(msg, 2) + 32;
        float x = f.x + (f.size - w) / 2;
        ui.rect(x, f.y + 16, w, 40, {0.0f, 0.0f, 0.0f, 0.6f});
        ui.text(x + 16, f.y + 28, msg, 2, Theme::text);
    }
}

// ---- Window / input -------------------------------------------

// GLFW calls this when something goes wrong (e.g. no display).
static void onGlfwError(int code, const char* message) {
    std::fprintf(stderr, "GLFW error %d: %s\n", code, message);
}

// Switch between fullscreen and a normal window.
static void toggleFullscreen(GLFWwindow* window) {
    if (glfwGetWindowMonitor(window)) {
        glfwSetWindowMonitor(window, nullptr, 100, 100, WINDOWED_W, WINDOWED_H, 0);
    } else {
        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
    }
}

// Called when a key is pressed or released.
static void onKey(GLFWwindow* window, int key, int /*scancode*/, int action, int /*mods*/) {
    if (action != GLFW_PRESS) return;
    AppState* app = (AppState*)glfwGetWindowUserPointer(window);

    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, GLFW_TRUE); break;
        case GLFW_KEY_SPACE:  app->paused = !app->paused; break;
        case GLFW_KEY_R:      resetSimulation(*app); break;
        case GLFW_KEY_G:      app->renderer.showGridLines = !app->renderer.showGridLines; break;
        case GLFW_KEY_F11:    app->wantFullscreenToggle = true; break;
        case GLFW_KEY_P:      app->wantScreenshot = true; break;
        case GLFW_KEY_T:      app->sim.windTunnel = !app->sim.windTunnel; break;
        case GLFW_KEY_V:      app->sim.vorticityConfinement = !app->sim.vorticityConfinement; break;
        case GLFW_KEY_N:      app->sim.noSlip = !app->sim.noSlip; break;
        case GLFW_KEY_C:      clearAllTools(*app); break;
        case GLFW_KEY_Q:      app->tool = Tool::Stir; break;
        case GLFW_KEY_W:      app->tool = Tool::Heater; break;
        case GLFW_KEY_E:      app->tool = Tool::Cooler; break;
        case GLFW_KEY_O:      app->tool = Tool::Obstacle; break;
        case GLFW_KEY_F:      app->tool = Tool::Fan; break;
        default:
            // Keys 1..6 choose a fluid.
            if (key >= GLFW_KEY_1 && key < GLFW_KEY_1 + FLUID_TYPE_COUNT) {
                selectFluid(*app, key - GLFW_KEY_1);
            }
            break;
    }
}

// Apply the mouse to the fluid, depending on the tool. mouseX/mouseY
// are in framebuffer pixels from the TOP-left of the window.
static void handleFluidMouse(GLFWwindow* window, AppState& app, const Layout& L,
                             float mouseX, float mouseY) {
    const ViewArea& f = L.fluid;
    // Pixel -> grid cell. Grid y goes UP, screen y goes DOWN, so flip.
    float x = (mouseX - f.x) / f.size * GRID_W;
    float y = (1.0f - (mouseY - f.y) / f.size) * GRID_H;
    app.mouseGridX = x;
    app.mouseGridY = y;

    bool leftDown  = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)  == GLFW_PRESS;
    bool rightDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    bool leftClick  = leftDown && !app.leftWasDown;
    bool rightClick = rightDown && !app.rightWasDown;
    bool insideFluid = mouseX >= f.x && mouseX < f.x + f.size &&
                       mouseY >= f.y && mouseY < f.y + f.size;

    // A stroke starts with a press inside the fluid and lasts until the
    // buttons are released. (Dragging a slider never starts one.)
    if ((leftClick || rightClick) && insideFluid && !app.ui.isDraggingSlider()) {
        app.strokeActive = true;
        app.showHint = false;
        app.lastMouseGridX = x;
        app.lastMouseGridY = y;
        if (app.tool == Tool::Fan && leftClick) {
            app.fanDragActive = true;
            app.fanStartX = x;
            app.fanStartY = y;
        }
    }
    bool released = !leftDown && !rightDown;

    switch (app.tool) {
        case Tool::Heater:
        case Tool::Cooler:
            // Act once per click.
            if (app.strokeActive && leftClick) {
                placeHeatSource(app, x, y, app.tool == Tool::Heater ? HEATER_TEMPERATURE : COOLER_TEMPERATURE);
            }
            if (app.strokeActive && rightClick) {
                int i = findClosest(app.sim.heatSources, x, y);
                if (i >= 0) app.sim.heatSources.erase(app.sim.heatSources.begin() + i);
            }
            break;

        case Tool::Fan:
            if (app.strokeActive && rightClick) {
                int i = findClosest(app.sim.fans, x, y);
                if (i >= 0) app.sim.fans.erase(app.sim.fans.begin() + i);
            }
            // The fan is placed when the button is released.
            if (app.fanDragActive && !leftDown) {
                placeFan(app, app.fanStartX, app.fanStartY, x - app.fanStartX, y - app.fanStartY);
                app.fanDragActive = false;
            }
            break;

        case Tool::Obstacle:
            if (app.strokeActive) {
                // Paint along the line since last frame, so fast strokes have no gaps.
                float lastX = app.lastMouseGridX, lastY = app.lastMouseGridY;
                float distance = std::hypot(x - lastX, y - lastY);
                int count = std::max(1, (int)std::ceil(distance / (OBSTACLE_BRUSH * 0.5f)));
                for (int i = 1; i <= count; ++i) {
                    float t = (float)i / count;
                    app.sim.paintSolid(lastX + t * (x - lastX), lastY + t * (y - lastY),
                                       OBSTACLE_BRUSH, leftDown);
                }
            }
            break;

        case Tool::Stir:
            if (app.strokeActive) {
                float lastX = app.lastMouseGridX, lastY = app.lastMouseGridY;
                // Mouse velocity in cells per (simulated) second.
                float velX = (x - lastX) / SIM_DT;
                float velY = (y - lastY) / SIM_DT;

                // A fast mouse can jump many cells in one frame. To draw a
                // continuous stroke instead of separate dots, place several
                // splats along the line from the last position to this one.
                float distance = std::hypot(x - lastX, y - lastY);
                int count = std::max(1, (int)std::ceil(distance / (SPLAT_RADIUS * 0.5f)));
                // Left button pours the fluid (at its own temperature); right only stirs.
                float amount = leftDown ? POUR_PER_FRAME / count : 0.0f;
                float temperature = FLUID_TYPES[app.fluidIndex].temperature;

                for (int i = 1; i <= count; ++i) {
                    float t = (float)i / count;
                    app.sim.addSplat(lastX + t * (x - lastX), lastY + t * (y - lastY),
                                     velX, velY, amount, temperature, SPLAT_RADIUS);
                }
            }
            break;
    }

    if (released) app.strokeActive = false;
    app.lastMouseGridX = x;
    app.lastMouseGridY = y;
    app.leftWasDown = leftDown;
    app.rightWasDown = rightDown;
}

// ---- Main -----------------------------------------------------

// A file name like "fluidlab_20261216_153012.png" (date and time).
static std::string timestampedFileName() {
    char buf[64];
    std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "fluidlab_%Y%m%d_%H%M%S.png", std::localtime(&now));
    return buf;
}

int main(int argc, char** argv) {
    // ---- Command line options ----
    bool startWindowed = false;
    int startFluid = 0;
    const char* screenshotAndQuit = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--windowed") == 0) {
            startWindowed = true;
        } else if (std::strcmp(argv[i], "--fluid") == 0 && i + 1 < argc) {
            startFluid = std::clamp(std::atoi(argv[++i]) - 1, 0, FLUID_TYPE_COUNT - 1);
        } else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) {
            screenshotAndQuit = argv[++i];
        } else {
            std::printf("Usage: fluidlab [--windowed] [--fluid 1-6] [--screenshot FILE.png]\n");
            return 1;
        }
    }

    glfwSetErrorCallback(onGlfwError);
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialise GLFW\n");
        return 1;
    }

    // Ask for OpenGL 3.3 "core" (modern OpenGL, no old deprecated functions).
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    // Open fullscreen on the main monitor, at the monitor's own resolution
    // (or as a normal window with --windowed).
    GLFWwindow* window = nullptr;
    if (startWindowed) {
        window = glfwCreateWindow(WINDOWED_W, WINDOWED_H, "Fluid Lab", nullptr, nullptr);
    } else {
        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        window = glfwCreateWindow(mode->width, mode->height, "Fluid Lab", monitor, nullptr);
    }
    if (!window) {
        std::fprintf(stderr, "Failed to create window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);   // vsync: wait for the screen refresh, avoids tearing

    // Load the OpenGL functions (glad asks GLFW for their addresses).
    if (!gladLoadGL(glfwGetProcAddress)) {
        std::fprintf(stderr, "Failed to load OpenGL functions\n");
        return 1;
    }
    std::printf("OpenGL %s on %s\n", glGetString(GL_VERSION), glGetString(GL_RENDERER));

    AppState app;
    app.sim.init(GRID_W, GRID_H);
    app.sim.vorticityStrength = VORTICITY_STRENGTH;
    selectFluid(app, startFluid);   // water unless --fluid was given
    if (!app.renderer.init(GRID_W, GRID_H) || !app.ui.init()) {
        std::fprintf(stderr, "Renderer setup failed\n");
        return 1;
    }

    // Let the key callback find our AppState.
    glfwSetWindowUserPointer(window, &app);
    glfwSetKeyCallback(window, onKey);

    // The colors of every grid cell, 3 floats (r, g, b) each.
    std::vector<float> gridColors(GRID_W * GRID_H * 3);

    // For the FPS / timing display.
    double fpsTimer = glfwGetTime();
    int framesCounted = 0;
    double simTimeTotal = 0.0;   // seconds spent inside sim.step()
    int frameNumber = 0;

    // ---- Main loop: runs once per frame until the window closes ----
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();   // handle keyboard, mouse, window events

        if (app.wantFullscreenToggle) {
            toggleFullscreen(window);
            app.wantFullscreenToggle = false;
        }

        // Sizes: the framebuffer is in real pixels, the window/mouse in
        // "screen coordinates". They differ on high-DPI screens, so
        // convert the mouse into framebuffer pixels.
        int fbW, fbH, winW, winH;
        glfwGetFramebufferSize(window, &fbW, &fbH);
        glfwGetWindowSize(window, &winW, &winH);
        if (fbW == 0 || fbH == 0 || winW == 0 || winH == 0) {   // minimized
            glfwWaitEvents();
            continue;
        }
        double cursorX, cursorY;
        glfwGetCursorPos(window, &cursorX, &cursorY);
        float mouseX = (float)(cursorX * fbW / winW);
        float mouseY = (float)(cursorY * fbH / winH);
        bool leftDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        bool leftClicked = leftDown && !app.leftWasDown;
        // Automatic screenshot mode: behave as if the mouse were far away.
        if (screenshotAndQuit) {
            mouseX = mouseY = -1000.0f;
            leftDown = leftClicked = false;
        }

        Layout layout = computeLayout(fbW, fbH);
        app.mouseScreenX = mouseX;
        app.mouseScreenY = mouseY;

        // 1) Interface: describe the panels (button clicks act right away).
        app.ui.beginFrame(fbW, fbH, mouseX, mouseY, leftDown, leftClicked);
        buildLeftPanel(app, layout);
        buildRightPanel(app, layout);

        // 2) Mouse in the fluid -> forces.
        if (!screenshotAndQuit) handleFluidMouse(window, app, layout, mouseX, mouseY);

        // 3) Simulate one step (and measure how long it takes).
        if (!app.paused) {
            double t0 = glfwGetTime();
            app.sim.step(SIM_DT);
            simTimeTotal += glfwGetTime() - t0;
        }

        // 4) Draw: fluid first, then the interface on top.
        makeFluidColors(app.sim.concentration(), app.sim.temperature(), app.sim.solidMask(),
                        FLUID_TYPES[app.fluidIndex].color, ROOM_TEMPERATURE, gridColors);
        app.renderer.uploadGrid(gridColors);
        app.renderer.draw(fbW, fbH, layout.fluid);
        buildFluidOverlay(app, layout);
        app.ui.render();

        // Screenshot: read the frame BEFORE swapping (afterwards it's gone).
        // With --screenshot we wait a few frames so the window has settled.
        frameNumber++;
        if (app.wantScreenshot) {
            saveScreenshot(timestampedFileName(), fbW, fbH);
            app.wantScreenshot = false;
        }
        if (screenshotAndQuit && frameNumber == 30) {
            saveScreenshot(screenshotAndQuit, fbW, fbH);
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        }

        glfwSwapBuffers(window);   // show the finished frame

        // 5) Update the stats numbers twice a second.
        framesCounted++;
        double now = glfwGetTime();
        if (now - fpsTimer >= 0.5) {
            app.shownFps = (float)(framesCounted / (now - fpsTimer));
            app.shownSimMs = (float)(1000.0 * simTimeTotal / framesCounted);
            app.shownAvgTemp = app.sim.averageTemperature();
            app.shownMaxTemp = app.sim.maxTemperature();
            app.shownMinTemp = app.sim.minTemperature();
            fpsTimer = now;
            framesCounted = 0;
            simTimeTotal = 0.0;
        }
    }

    app.ui.shutdown();
    app.renderer.shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
