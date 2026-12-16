// ---------------------------------------------------------------
// main.cpp - Fluid Lab: the application (window, layout, input, loop).
//
// Screen layout:
//   [ left panel: choose fluid + its properties ] [ fluid ] [ right panel: controls + stats ]
//
// Controls:
//   Click a fluid button, or keys 1-6 = choose fluid
//   Tools (click a tool button, or Q / W / E):
//     Stir/Pour: left drag = pour the fluid, right drag = stir only
//     Heater:    left click = place, right click = remove
//     Cooler:    left click = place, right click = remove
//   Space = pause, R = reset, G = grid lines, P = screenshot,
//   F11 = fullscreen, Esc = quit
//
// Command line options:
//   --windowed             start in a window instead of fullscreen
//   --fluid N              start with fluid N (1-6)
//   --screenshot FILE.png  save one frame to FILE.png and quit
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

// Window size when not fullscreen.
const int WINDOWED_W = 1500;
const int WINDOWED_H = 860;

// ---- Application state ----------------------------------------

// What the mouse does inside the fluid.
enum class Tool { Stir, Heater, Cooler };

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

    // Mouse stroke: only stir if the drag STARTED inside the fluid, so
    // clicking a button never splashes ink.
    bool strokeActive = false;
    float lastMouseGridX = 0, lastMouseGridY = 0;
    bool leftWasDown = false, rightWasDown = false;
    float mouseScreenX = 0, mouseScreenY = 0;   // pixels, for drawing the tool preview

    // Numbers shown in the stats panel (updated twice a second).
    float shownFps = 0;
    float shownSimMs = 0;
    float shownAvgTemp = ROOM_TEMPERATURE;
    float shownMaxTemp = ROOM_TEMPERATURE;
    float shownMinTemp = ROOM_TEMPERATURE;
};

// Start over: still air at room temperature, plus a pool at the
// bottom if the chosen fluid is a liquid. Heaters/coolers are kept, so
// you can compare fluids with the same heater.
static void resetSimulation(AppState& app) {
    app.sim.reset();
    if (!FLUID_TYPES[app.fluidIndex].isGas) {
        app.sim.fillBottom(POOL_FRACTION);
    }
    app.showHint = true;
}

// Switch to another fluid: convert its REAL properties into simulation
// units (see fluids.h) and hand them to the simulation. Then start
// over, so every fluid starts from the same calm state - a fair test.
static void selectFluid(AppState& app, int index) {
    app.fluidIndex = index;
    const FluidType& fluid = FLUID_TYPES[index];
    FluidSim& sim = app.sim;
    sim.gravity            = accelerationToSim(GRAVITY_REAL, GRID_W);
    sim.atwood             = atwoodNumber(fluid);
    sim.expansionFluid     = fluid.expansion;
    sim.expansionAir       = GAS_EXPANSION;
    sim.viscosityFluid     = viscosityToSim(fluid.viscosity, GRID_W);
    sim.viscosityAir       = viscosityToSim(AIR_VISCOSITY, GRID_W);
    sim.ambientTemperature = ROOM_TEMPERATURE;
    resetSimulation(app);
}

// Mouse in the fluid, in grid cells -> place or remove a heater/cooler.
static void placeHeatSource(AppState& app, float x, float y, float temperature) {
    if ((int)app.sim.heatSources.size() >= MAX_HEAT_SOURCES) return;
    app.sim.heatSources.push_back({x, y, HEAT_SOURCE_RADIUS, temperature});
}

static void removeHeatSourceAt(AppState& app, float x, float y) {
    // Remove the closest heater/cooler, if the mouse is on (or near) one.
    std::vector<HeatSource>& sources = app.sim.heatSources;
    int closest = -1;
    float closestDistance = 1e9f;
    for (int i = 0; i < (int)sources.size(); ++i) {
        float d = std::hypot(sources[i].x - x, sources[i].y - y);
        if (d < sources[i].radius * 1.5f && d < closestDistance) {
            closest = i;
            closestDistance = d;
        }
    }
    if (closest >= 0) sources.erase(sources.begin() + closest);
}

static const char* toolName(Tool tool) {
    switch (tool) {
        case Tool::Stir:   return "Stir / Pour";
        case Tool::Heater: return "Heater";
        case Tool::Cooler: return "Cooler";
    }
    return "";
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

    // Title, in the current fluid's color.
    ui.text(x, y, "FLUID LAB", 3, fluidColor(app.fluidIndex));
    y += 30;
    ui.text(x, y, "2D fluid simulator", 2, Theme::textDim);
    y += 34;

    // Fluid buttons, grouped into liquids and gases.
    for (int group = 0; group < 2; ++group) {
        bool gases = (group == 1);
        y = sectionHeading(ui, x, y, gases ? "GASES" : "LIQUIDS");
        for (int i = 0; i < FLUID_TYPE_COUNT; ++i) {
            if (FLUID_TYPES[i].isGas != gases) continue;
            std::string key = "[" + std::to_string(i + 1) + "]";
            Color swatch = fluidColor(i);
            if (ui.button(x, y, w, BUTTON_H, FLUID_TYPES[i].name, key,
                          i == app.fluidIndex, swatch, &swatch)) {
                selectFluid(app, i);
            }
            y += BUTTON_H + BUTTON_GAP;
        }
        y += 10;
    }

    // Properties card for the selected fluid (real-world values).
    // The card is sized to fit: 5 rows plus the wrapped description.
    const FluidType& fluid = FLUID_TYPES[app.fluidIndex];
    float cx = x + CARD_PAD, cw = w - 2 * CARD_PAD;
    float descriptionH = ui.wrappedHeight(cw, fluid.description, 2);
    y = sectionHeading(ui, x, y, "PROPERTIES");
    ui.rect(x, y, w, cardHeight(7, 10 + descriptionH), Theme::card);
    y += CARD_PAD;
    y = infoRow(ui, cx, y, cw, "Type", fluid.isGas ? "Gas" : "Liquid");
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
    ui.textWrapped(cx, y, cw, fluid.description, 2, Theme::textDim);
}

static void buildRightPanel(AppState& app, const Layout& L, bool fullscreen) {
    UI& ui = app.ui;
    ui.rect(L.rightX, L.panelY, L.panelW, L.panelH, Theme::panel);

    float x = L.rightX + PANEL_PAD;
    float w = L.panelW - 2 * PANEL_PAD;
    float y = L.panelY + PANEL_PAD;
    float cx = x + CARD_PAD, cw = w - 2 * CARD_PAD;   // inside a card
    Color accent = fluidColor(app.fluidIndex);

    // Simulation buttons.
    y = sectionHeading(ui, x, y, "SIMULATION");
    if (ui.button(x, y, w, BUTTON_H, app.paused ? "Resume" : "Pause", "[Space]",
                  app.paused, accent)) {
        app.paused = !app.paused;
    }
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, w, BUTTON_H, "Reset", "[R]", false, accent)) {
        resetSimulation(app);
    }
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, w, BUTTON_H,
                  app.renderer.showGridLines ? "Grid: On" : "Grid: Off", "[G]",
                  app.renderer.showGridLines, accent)) {
        app.renderer.showGridLines = !app.renderer.showGridLines;
    }
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, w, BUTTON_H, fullscreen ? "Windowed" : "Fullscreen", "[F11]",
                  false, accent)) {
        app.wantFullscreenToggle = true;   // done in the main loop, not mid-frame
    }
    y += BUTTON_H + BUTTON_GAP + 10;

    // Tools: what the mouse does in the fluid.
    y = sectionHeading(ui, x, y, "TOOLS");
    const Tool tools[] = {Tool::Stir, Tool::Heater, Tool::Cooler};
    const char* toolKeys[] = {"[Q]", "[W]", "[E]"};
    const Color heaterColor = {1.0f, 0.35f, 0.15f, 1.0f};
    const Color coolerColor = {0.3f, 0.7f, 1.0f, 1.0f};
    for (int i = 0; i < 3; ++i) {
        Tool t = tools[i];
        Color swatch = (t == Tool::Heater) ? heaterColor : (t == Tool::Cooler) ? coolerColor : accent;
        if (ui.button(x, y, w, BUTTON_H, toolName(t), toolKeys[i], app.tool == t, swatch, &swatch)) {
            app.tool = t;
        }
        y += BUTTON_H + BUTTON_GAP;
    }
    // What the selected tool does.
    std::string help;
    if (app.tool == Tool::Stir) {
        help = std::string("Left drag: pour ") + FLUID_TYPES[app.fluidIndex].name + ". Right drag: stir only.";
    } else {
        help = formatNumber(app.tool == Tool::Heater ? "Click: place a heater (%.0f C)." : "Click: place a cooler (%.0f C).",
                            app.tool == Tool::Heater ? HEATER_TEMPERATURE : COOLER_TEMPERATURE)
             + " Right-click: remove.";
    }
    y += 2;
    y += ui.textWrapped(x, y, w, help, 2, Theme::textDim);
    y += 10;

    // Live numbers.
    y = sectionHeading(ui, x, y, "STATS");
    ui.rect(x, y, w, cardHeight(7), Theme::card);
    y += CARD_PAD;
    y = infoRow(ui, cx, y, cw, "FPS", formatNumber("%.0f", app.shownFps));
    y = infoRow(ui, cx, y, cw, "Step time", formatNumber("%.1f ms", app.shownSimMs));
    y = infoRow(ui, cx, y, cw, "Sub-steps", std::to_string(app.sim.lastSubsteps));
    y = infoRow(ui, cx, y, cw, "Visc. passes", std::to_string(app.sim.lastViscosityIterations));
    y = infoRow(ui, cx, y, cw, "Avg temp", formatNumber("%.1f C", app.shownAvgTemp));
    y = infoRow(ui, cx, y, cw, "Min / max",
                formatNumber("%.0f", app.shownMinTemp) + formatNumber(" / %.0f C", app.shownMaxTemp));
    infoRow(ui, cx, y, cw, "Heat tools",
            std::to_string(app.sim.heatSources.size()) + " / " + std::to_string(MAX_HEAT_SOURCES));
}

// Things drawn on top of the fluid itself: border, hint, paused banner.
static void buildFluidOverlay(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    const ViewArea& f = L.fluid;
    ui.rectOutline(f.x - 2, f.y - 2, f.size + 4, f.size + 4, 2, fluidColor(app.fluidIndex, 0.5f));

    // Heaters and coolers: a soft disc plus a ring, red or blue.
    float cellPixels = (float)f.size / GRID_W;   // screen pixels per grid cell
    for (const HeatSource& source : app.sim.heatSources) {
        bool heater = source.temperature > ROOM_TEMPERATURE;
        Color c = heater ? Color{1.0f, 0.35f, 0.15f, 1.0f} : Color{0.3f, 0.7f, 1.0f, 1.0f};
        float sx = f.x + source.x * cellPixels;
        float sy = f.y + (GRID_H - source.y) * cellPixels;   // grid y goes up, screen y goes down
        float r = source.radius * cellPixels;
        ui.circle(sx, sy, r, 0, {c.r, c.g, c.b, 0.18f});
        ui.circle(sx, sy, r, 2, c);
        const char* letter = heater ? "H" : "C";
        ui.text(sx - 7, sy - 8, letter, 2, c);
    }

    // Preview of where a heater/cooler would go.
    if (app.tool != Tool::Stir && ui.isHovered(f.x, f.y, f.size, f.size)) {
        float mx = app.mouseScreenX, my = app.mouseScreenY;
        Color c = (app.tool == Tool::Heater) ? Color{1.0f, 0.35f, 0.15f, 0.5f} : Color{0.3f, 0.7f, 1.0f, 0.5f};
        ui.circle(mx, my, HEAT_SOURCE_RADIUS * cellPixels, 2, c);
    }

    if (app.showHint) {
        const char* fluidName = FLUID_TYPES[app.fluidIndex].name;
        std::string line1, line2;
        if (app.tool == Tool::Stir) {
            line1 = std::string("Drag to pour ") + fluidName;
            line2 = "Left = pour   Right = stir only";
        } else {
            line1 = std::string("Click to place a ") + (app.tool == Tool::Heater ? "heater" : "cooler");
            line2 = "Right-click on one to remove it";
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
        case GLFW_KEY_Q:      app->tool = Tool::Stir; break;
        case GLFW_KEY_W:      app->tool = Tool::Heater; break;
        case GLFW_KEY_E:      app->tool = Tool::Cooler; break;
        default:
            // Keys 1..6 choose a fluid.
            if (key >= GLFW_KEY_1 && key < GLFW_KEY_1 + FLUID_TYPE_COUNT) {
                selectFluid(*app, key - GLFW_KEY_1);
            }
            break;
    }
}

// Apply the mouse to the fluid. mouseX/mouseY are in framebuffer
// pixels from the TOP-left of the window.
static void handleFluidMouse(GLFWwindow* window, AppState& app, const Layout& L,
                             float mouseX, float mouseY) {
    const ViewArea& f = L.fluid;
    // Pixel -> grid cell. Grid y goes UP, screen y goes DOWN, so flip.
    float x = (mouseX - f.x) / f.size * GRID_W;
    float y = (1.0f - (mouseY - f.y) / f.size) * GRID_H;

    bool leftDown  = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)  == GLFW_PRESS;
    bool rightDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    bool justPressed = (leftDown && !app.leftWasDown) || (rightDown && !app.rightWasDown);
    bool insideFluid = mouseX >= f.x && mouseX < f.x + f.size &&
                       mouseY >= f.y && mouseY < f.y + f.size;

    // Heater / cooler tools: act once per click.
    if (app.tool != Tool::Stir) {
        bool leftClick  = leftDown && !app.leftWasDown;
        bool rightClick = rightDown && !app.rightWasDown;
        if (insideFluid && leftClick) {
            placeHeatSource(app, x, y, app.tool == Tool::Heater ? HEATER_TEMPERATURE : COOLER_TEMPERATURE);
            app.showHint = false;
        }
        if (insideFluid && rightClick) removeHeatSourceAt(app, x, y);
        app.strokeActive = false;
        app.leftWasDown = leftDown;
        app.rightWasDown = rightDown;
        return;
    }

    // Stir / pour tool. A stroke starts with a press inside the fluid
    // and lasts until the buttons are released.
    if (justPressed && insideFluid) {
        app.strokeActive = true;
        app.showHint = false;
        app.lastMouseGridX = x;
        app.lastMouseGridY = y;
    }
    if (!leftDown && !rightDown) app.strokeActive = false;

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

        Layout layout = computeLayout(fbW, fbH);
        app.mouseScreenX = mouseX;
        app.mouseScreenY = mouseY;

        // 1) Interface: describe the panels (button clicks act right away).
        app.ui.beginFrame(fbW, fbH, mouseX, mouseY, leftClicked);
        buildLeftPanel(app, layout);
        buildRightPanel(app, layout, glfwGetWindowMonitor(window) != nullptr);

        // 2) Mouse in the fluid -> forces.
        handleFluidMouse(window, app, layout, mouseX, mouseY);

        // 3) Simulate one step (and measure how long it takes).
        if (!app.paused) {
            double t0 = glfwGetTime();
            app.sim.step(SIM_DT);
            simTimeTotal += glfwGetTime() - t0;
        }

        // 4) Draw: fluid first, then the interface on top.
        makeFluidColors(app.sim.concentration(), app.sim.temperature(),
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
