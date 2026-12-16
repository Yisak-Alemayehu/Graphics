// ---------------------------------------------------------------
// main3d.cpp - Fluid Lab 3D: the application (Milestone 9).
//
// The same fluids, physics and panels as the 2D app, in a 3D box that
// you look at from any side.
//
// Controls:
//   Click a fluid button, or keys 1-6 = choose fluid
//   Camera: RIGHT-drag (or the Rotate tool, or the arrow keys) = rotate,
//           scroll wheel (or + / -) = zoom
//   Tools (click a tool button, or the key):
//     Rotate [Q]:   left drag = rotate the view (handy on a touchpad)
//     Pour [W]:     left drag = pour the fluid (and push it along)
//     Stir [E]:     left drag = stir only
//     Heater [A], Cooler [S]: click the floor = place; click one = remove
//     Obstacle [D]: click the floor = place a ball; click one = remove
//   Sliders: gravity, wind speed. Buttons: no-slip / free-slip walls.
//   Space = pause, R = reset, T = wind tunnel, V = vorticity confinement,
//   N = switch wall type, C = clear all tools, P = screenshot,
//   F11 = fullscreen, Esc = quit
//
// Command line options:
//   --windowed             start in a window instead of fullscreen
//   --fluid N              start with fluid N (1-6)
//   --grid N               grid size: 32, 48 or 64 cells across (default 64)
//   --screenshot FILE.png  save one frame to FILE.png and quit
// ---------------------------------------------------------------

#define GLAD_GL_IMPLEMENTATION
#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include "fluid3d.h"
#include "fluids.h"
#include "panel.h"
#include "render3d.h"
#include "ui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

// ---- Settings -------------------------------------------------

// Grid sizes offered (cells across, including the wall ring). 64^3 is
// about the most this laptop's 2 CPU cores can simulate at 30+ FPS.
const int GRID_SIZES[] = {32, 48, 64};
const int DEFAULT_GRID = 64;

const float SIM_DT = 1.0f / 60.0f;
const float POOL_FRACTION = 0.35f;
const float POUR_PER_FRAME = 1.0f;

// Tool sizes, in WORLD units (the box is 1 x 1 x 1), so they stay the
// same size whatever the grid resolution.
const float SPLAT_RADIUS = 0.05f;
const float HEAT_SOURCE_RADIUS = 0.09f;    // the region a heater heats
const float HEATER_DRAWN_RADIUS = 0.045f;  // the glowing ball drawn in the middle of it
const float OBSTACLE_RADIUS = 0.11f;
const int MAX_HEAT_SOURCES = 8;
const int MAX_OBSTACLES = 6;
const float HEATER_TEMPERATURE = 90.0f;
const float COOLER_TEMPERATURE = 5.0f;

const float MAX_GRAVITY = 2.0f;       // x Earth's gravity
const float MAX_WIND_SPEED = 2.0f;    // m/s
const float VORTICITY_STRENGTH = 10.0f;

const int WINDOWED_W = 1500;
const int WINDOWED_H = 860;

const Color HEATER_COLOR   = {1.0f, 0.35f, 0.15f, 1.0f};
const Color COOLER_COLOR   = {0.3f, 0.7f, 1.0f, 1.0f};
const Color WIND_COLOR     = {0.75f, 1.0f, 0.55f, 1.0f};
const Color OBSTACLE_COLOR = {0.62f, 0.64f, 0.68f, 1.0f};

// How each liquid looks: how quickly light dies inside it (per box
// width) and how much its surface hides what is behind it.
struct LiquidLook { float opacity, surfaceAlpha; };
static LiquidLook liquidLook(int fluidIndex) {
    switch (fluidIndex) {
        case 0:  return {4.0f, 0.25f};    // water: clear
        case 1:  return {9.0f, 0.5f};     // oil
        default: return {22.0f, 0.8f};    // honey: almost opaque
    }
}

// ---- Application state ----------------------------------------

enum class Tool { Rotate, Pour, Stir, Heater, Cooler, Obstacle };

// A heater/cooler or obstacle ball, kept in WORLD units by the app
// (converted to grid cells for the simulation).
struct WorldBall {
    Vec3 center;
    float radius;
    float temperature;   // heaters/coolers only
};

struct AppState {
    FluidSim3D sim;
    VolumeRenderer renderer;
    UI ui;
    Camera3D camera;

    int gridSize = DEFAULT_GRID;
    bool paused = false;
    int fluidIndex = 0;
    Tool tool = Tool::Rotate;
    bool showHint = true;
    bool wantFullscreenToggle = false;
    bool wantScreenshot = false;

    float gravityScale = 1.0f;
    float windSpeedReal = 0.5f;   // m/s

    std::vector<WorldBall> heatSources;
    std::vector<WorldBall> obstacles;

    // Mouse
    bool leftWasDown = false, rightWasDown = false;
    bool strokeActive = false;     // a left drag that started in the view
    bool rotating = false;         // a drag that rotates the camera
    float lastMouseX = 0, lastMouseY = 0;
    Vec3 lastStrokePoint;
    float scrollAmount = 0;        // collected by the scroll callback

    // Shown in the stats panel (updated twice a second).
    float shownFps = 0, shownSimMs = 0;
    float shownMaxSpeed = 0, shownAvgTemp = ROOM_TEMPERATURE;
};

// ---- World <-> grid -------------------------------------------
//
// The inside of the box (world 0..1) covers cells 1 .. N-2. Cell i's
// center is at world (i - 0.5) / (N - 2).
static float worldToGrid(const AppState& app, float w) { return w * (app.gridSize - 2) + 0.5f; }
static float worldToCells(const AppState& app, float length) { return length * (app.gridSize - 2); }

// Copy the app's balls to the simulation (in grid cells).
static void syncToolsToSim(AppState& app) {
    FluidSim3D& sim = app.sim;
    sim.heatSources.clear();
    for (const WorldBall& b : app.heatSources) {
        sim.heatSources.push_back({worldToGrid(app, b.center.x), worldToGrid(app, b.center.y),
                                   worldToGrid(app, b.center.z), worldToCells(app, b.radius),
                                   b.temperature});
    }
    sim.obstacles.clear();
    for (const WorldBall& b : app.obstacles) {
        sim.obstacles.push_back({worldToGrid(app, b.center.x), worldToGrid(app, b.center.y),
                                 worldToGrid(app, b.center.z), worldToCells(app, b.radius)});
    }
    sim.rebuildSolids();
}

static void resetSimulation(AppState& app) {
    app.sim.reset();
    if (!FLUID_TYPES[app.fluidIndex].isGas) app.sim.fillBottom(POOL_FRACTION);
    app.sim.rebuildSolids();   // no fluid inside obstacles
    app.showHint = true;
}

// Slider values (real units) -> simulation units. The cell size
// depends on the grid size, so this is redone when the grid changes.
static void applyEnvironment(AppState& app) {
    app.sim.gravity   = accelerationToSim(GRAVITY_REAL * app.gravityScale, app.gridSize - 2);
    app.sim.windSpeed = speedToSim(app.windSpeedReal, app.gridSize - 2);
}

static void selectFluid(AppState& app, int index) {
    app.fluidIndex = index;
    const FluidType& fluid = FLUID_TYPES[index];
    int cells = app.gridSize - 2;   // the box (1 m) is this many cells wide
    FluidSim3D& sim = app.sim;
    sim.atwood             = atwoodNumber(fluid);
    sim.expansionFluid     = fluid.expansion;
    sim.expansionAir       = GAS_EXPANSION;
    sim.viscosityFluid     = viscosityToSim(fluid.viscosity, cells);
    sim.viscosityAir       = viscosityToSim(AIR_VISCOSITY, cells);
    sim.ambientTemperature = ROOM_TEMPERATURE;
    sim.streaksInWind      = fluid.isGas;
    applyEnvironment(app);
    resetSimulation(app);
}

// A new grid size: make a new grid and set everything up again.
static void changeGridSize(AppState& app, int size) {
    if (size == app.gridSize) return;
    app.gridSize = size;
    app.sim.init(size, size, size);
    app.renderer.resizeGrid(size, size, size);
    syncToolsToSim(app);
    selectFluid(app, app.fluidIndex);
}

static void clearAllTools(AppState& app) {
    app.heatSources.clear();
    app.obstacles.clear();
    syncToolsToSim(app);
}

static void addCenterObstacle(AppState& app) {
    // Near the inlet, so the wind tunnel's wake has room behind it.
    if ((int)app.obstacles.size() >= MAX_OBSTACLES) return;
    app.obstacles.push_back({{0.28f, 0.5f, 0.5f}, OBSTACLE_RADIUS, 0.0f});
    syncToolsToSim(app);
}

// Click on the floor at (x, z): remove a ball there, or add a new one.
static void toggleBallAt(AppState& app, std::vector<WorldBall>& balls, int maxCount,
                         WorldBall newBall) {
    for (size_t i = 0; i < balls.size(); ++i) {
        float dx = balls[i].center.x - newBall.center.x;
        float dz = balls[i].center.z - newBall.center.z;
        if (std::sqrt(dx * dx + dz * dz) < balls[i].radius * 1.2f) {
            balls.erase(balls.begin() + i);
            syncToolsToSim(app);
            return;
        }
    }
    if ((int)balls.size() < maxCount) {
        balls.push_back(newBall);
        syncToolsToSim(app);
    }
}

static const char* toolName(Tool tool) {
    switch (tool) {
        case Tool::Rotate:   return "Rotate view";
        case Tool::Pour:     return "Pour";
        case Tool::Stir:     return "Stir";
        case Tool::Heater:   return "Heater";
        case Tool::Cooler:   return "Cooler";
        case Tool::Obstacle: return "Obstacle ball";
    }
    return "";
}

static Color toolColor(Tool tool, Color accent) {
    switch (tool) {
        case Tool::Heater:   return HEATER_COLOR;
        case Tool::Cooler:   return COOLER_COLOR;
        case Tool::Obstacle: return OBSTACLE_COLOR;
        case Tool::Rotate:   return Theme::textDim;
        default:             return accent;
    }
}

// ---- Mouse -> 3D ----------------------------------------------

// The ray from the eye through the mouse position.
static Vec3 mouseRay(const AppState& app, const ViewArea& f, float mouseX, float mouseY) {
    float u = (mouseX - f.x) / f.size * 2.0f - 1.0f;
    float v = 1.0f - (mouseY - f.y) / f.size * 2.0f;
    return app.camera.rayDirection(u, v);
}

// Where the mouse ray meets the box's floor (y = 0). False if it misses.
static bool mouseOnFloor(const AppState& app, Vec3 dir, Vec3& hit) {
    Vec3 eye = app.camera.eye();
    if (dir.y >= -1e-4f) return false;
    float t = -eye.y / dir.y;
    hit = eye + dir * t;
    return hit.x > 0.0f && hit.x < 1.0f && hit.z > 0.0f && hit.z < 1.0f;
}

// The point under the mouse on a plane through the middle of the box,
// facing the camera (like a sheet of glass you draw on), kept inside
// the box. Used to pour and stir.
static Vec3 mouseInBox(const AppState& app, Vec3 dir) {
    Vec3 eye = app.camera.eye();
    Vec3 forward, right, up;
    app.camera.axes(forward, right, up);
    Vec3 center = {0.5f, 0.5f, 0.5f};
    float t = dot(center - eye, forward) / std::max(1e-4f, dot(dir, forward));
    Vec3 p = eye + dir * t;
    const float m = 0.04f;
    p.x = std::clamp(p.x, m, 1 - m);
    p.y = std::clamp(p.y, m, 1 - m);
    p.z = std::clamp(p.z, m, 1 - m);
    return p;
}

// ---- Panels ---------------------------------------------------

static void buildLeftPanel(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    ui.rect(L.leftX, L.panelY, L.panelW, L.panelH, Theme::panel);
    float x = L.leftX + PANEL_PAD;
    float w = L.panelW - 2 * PANEL_PAD;
    float y = L.panelY + PANEL_PAD;
    float halfW = (w - BUTTON_GAP) / 2;
    Color accent = fluidColor(app.fluidIndex);

    ui.text(x, y, "FLUID LAB 3D", 3, accent);
    y += 30;
    ui.text(x, y, "3D fluid simulator", 2, Theme::textDim);
    y += 34;

    int clicked = -1;
    y = fluidButtons(ui, x, y, w, app.fluidIndex, clicked);
    if (clicked >= 0) selectFluid(app, clicked);
    y = propertiesCard(ui, x, y, w, app.fluidIndex);
    y += 10;

    y = sectionHeading(ui, x, y, "ENVIRONMENT");
    std::string gravityText = (app.gravityScale < 0.005f)
        ? std::string("off")
        : formatNumber("%.1fg ", app.gravityScale) + formatNumber("%.1f m/s2", GRAVITY_REAL * app.gravityScale);
    if (ui.slider(1, x, y, w, "Gravity", gravityText, app.gravityScale, 0.0f, MAX_GRAVITY, accent)) {
        applyEnvironment(app);
    }
    y += UI::SLIDER_H;
    if (ui.slider(2, x, y, w, "Wind", formatNumber("%.2f m/s", app.windSpeedReal),
                  app.windSpeedReal, 0.0f, MAX_WIND_SPEED, WIND_COLOR)) {
        applyEnvironment(app);
    }
    y += UI::SLIDER_H;
    if (ui.button(x, y, halfW, BUTTON_H, "No-slip", "", app.sim.noSlip, accent)) app.sim.noSlip = true;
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
    float cx = x + CARD_PAD, cw = w - 2 * CARD_PAD;
    float halfW = (w - BUTTON_GAP) / 2;
    float right = x + halfW + BUTTON_GAP;
    Color accent = fluidColor(app.fluidIndex);

    // Simulation switches, two per row.
    y = sectionHeading(ui, x, y, "SIMULATION");
    if (ui.button(x, y, halfW, BUTTON_H, "Pause", "", app.paused, accent)) app.paused = !app.paused;
    if (ui.button(right, y, halfW, BUTTON_H, "Reset", "", false, accent)) resetSimulation(app);
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, halfW, BUTTON_H, "Tunnel", "", app.sim.windTunnel, WIND_COLOR)) {
        app.sim.windTunnel = !app.sim.windTunnel;
    }
    if (ui.button(right, y, halfW, BUTTON_H, "Vorticity", "", app.sim.vorticityConfinement, accent)) {
        app.sim.vorticityConfinement = !app.sim.vorticityConfinement;
    }
    y += BUTTON_H + BUTTON_GAP;
    if (ui.button(x, y, halfW, BUTTON_H, "Clear all", "", false, accent)) clearAllTools(app);
    bool sharp = app.renderer.renderScale > 0.75f;
    if (ui.button(right, y, halfW, BUTTON_H, "Sharp view", "", sharp, accent)) {
        app.renderer.renderScale = sharp ? 0.5f : 1.0f;
    }
    y += BUTTON_H + BUTTON_GAP;

    // Grid size: "Grid" label, then three small buttons.
    ui.text(x, y + 9, "Grid", 2, Theme::textDim);
    float labelW = 56;
    float thirdW = (w - labelW - 2 * BUTTON_GAP) / 3;
    for (int i = 0; i < 3; ++i) {
        int size = GRID_SIZES[i];
        std::string label = std::to_string(size) + "^3";
        if (ui.button(x + labelW + i * (thirdW + BUTTON_GAP), y, thirdW, BUTTON_H, label, "",
                      app.gridSize == size, accent)) {
            changeGridSize(app, size);
        }
    }
    y += BUTTON_H + BUTTON_GAP + 10;

    // Tools.
    y = sectionHeading(ui, x, y, "TOOLS");
    const Tool tools[] = {Tool::Rotate, Tool::Pour, Tool::Stir, Tool::Heater, Tool::Cooler, Tool::Obstacle};
    const char* keys[] = {"[Q]", "[W]", "[E]", "[A]", "[S]", "[D]"};
    for (int i = 0; i < 6; ++i) {
        Color swatch = toolColor(tools[i], accent);
        if (ui.button(x, y, w, BUTTON_H, toolName(tools[i]), keys[i], app.tool == tools[i], swatch, &swatch)) {
            app.tool = tools[i];
        }
        y += BUTTON_H + BUTTON_GAP;
    }
    std::string help;
    switch (app.tool) {
        case Tool::Rotate:   help = "Drag to rotate. Scroll to zoom."; break;
        case Tool::Pour:     help = std::string("Drag to pour ") + FLUID_TYPES[app.fluidIndex].name + "."; break;
        case Tool::Stir:     help = "Drag to stir the fluid."; break;
        case Tool::Heater:   help = "Click the floor: add. Click one: remove."; break;
        case Tool::Cooler:   help = "Click the floor: add. Click one: remove."; break;
        case Tool::Obstacle: help = "Click the floor: add. Click one: remove."; break;
    }
    y += 2;
    y += ui.textWrapped(x, y, w, help, 2, Theme::textDim);
    if (app.tool == Tool::Obstacle) {
        y += 4;
        if (ui.button(x, y, w, BUTTON_H, "Add ball in the wind", "", false, accent)) addCenterObstacle(app);
        y += BUTTON_H;
    }
    y += 12;

    // Stats.
    y = sectionHeading(ui, x, y, "STATS");
    ui.rect(x, y, w, cardHeight(4), Theme::card);
    float cardBottom = y + cardHeight(4);
    y += CARD_PAD;
    y = infoRow(ui, cx, y, cw, "FPS", formatNumber("%.0f", app.shownFps));
    y = infoRow(ui, cx, y, cw, "Step time", formatNumber("%.1f ms", app.shownSimMs));
    y = infoRow(ui, cx, y, cw, "Max speed", formatNumber("%.2f m/s", app.shownMaxSpeed));
    infoRow(ui, cx, y, cw, "Avg temp", formatNumber("%.1f C", app.shownAvgTemp));

    const std::string footer = "Right-drag rotate, scroll zoom, F11 fullscreen, P screenshot, Esc quit";
    float footerH = ui.wrappedHeight(w, footer, 2);
    float footerY = L.panelY + L.panelH - PANEL_PAD - footerH;
    if (footerY > cardBottom + 10) ui.textWrapped(x, footerY, w, footer, 2, Theme::heading);
}

// Text drawn over the 3D view: border, hint, banners.
static void buildViewOverlay(AppState& app, const Layout& L) {
    UI& ui = app.ui;
    const ViewArea& f = L.fluid;
    ui.rectOutline(f.x - 2, f.y - 2, f.size + 4, f.size + 4, 2, fluidColor(app.fluidIndex, 0.5f));

    if (app.sim.windTunnel) {
        std::string msg = "WIND TUNNEL  >>>  " + formatNumber("%.2f m/s", app.windSpeedReal);
        ui.text(f.x + 14, f.y + 12, msg, 2, WIND_COLOR);
    }
    if (app.showHint) {
        std::string line1 = "Right-drag to rotate, scroll to zoom";
        std::string line2 = std::string("Tool: ") + toolName(app.tool);
        float y = f.y + f.size - 64;
        ui.text(f.x + (f.size - UI::textWidth(line1, 2)) / 2, y, line1, 2, Theme::text);
        ui.text(f.x + (f.size - UI::textWidth(line2, 2)) / 2, y + 26, line2, 2, Theme::textDim);
    }
    if (app.paused) {
        const std::string msg = "PAUSED - press Space";
        float w = UI::textWidth(msg, 2) + 32;
        float x = f.x + (f.size - w) / 2;
        ui.rect(x, f.y + 40, w, 40, {0.0f, 0.0f, 0.0f, 0.6f});
        ui.text(x + 16, f.y + 52, msg, 2, Theme::text);
    }
}

// Build the scene description for the renderer (balls, preview, look).
static Scene3D makeScene(const AppState& app, const ViewArea& f, float mouseX, float mouseY,
                         bool mouseInView) {
    Scene3D scene;
    const FluidType& fluid = FLUID_TYPES[app.fluidIndex];
    for (int k = 0; k < 3; ++k) scene.fluidColor[k] = fluid.color[k];
    scene.isGas = fluid.isGas;
    LiquidLook look = liquidLook(app.fluidIndex);
    scene.liquidOpacity = look.opacity;
    scene.surfaceAlpha = look.surfaceAlpha;
    scene.roomTemperature = ROOM_TEMPERATURE;

    for (const WorldBall& b : app.heatSources) {
        Color c = (b.temperature > ROOM_TEMPERATURE) ? HEATER_COLOR : COOLER_COLOR;
        scene.balls.push_back({b.center, HEATER_DRAWN_RADIUS, {c.r, c.g, c.b}, 1.0f});
    }
    for (const WorldBall& b : app.obstacles) {
        scene.balls.push_back({b.center, b.radius, {OBSTACLE_COLOR.r, OBSTACLE_COLOR.g, OBSTACLE_COLOR.b}, 0.0f});
    }

    // Tool preview under the mouse.
    if (mouseInView && !app.rotating) {
        Vec3 dir = mouseRay(app, f, mouseX, mouseY);
        Color c = toolColor(app.tool, fluidColor(app.fluidIndex));
        scene.hoverColor[0] = c.r; scene.hoverColor[1] = c.g; scene.hoverColor[2] = c.b;
        Vec3 hit;
        if (app.tool == Tool::Pour || app.tool == Tool::Stir) {
            scene.hoverMode = 2;
            scene.hoverPoint = mouseInBox(app, dir);
            scene.hoverRadius = SPLAT_RADIUS;
        } else if (app.tool != Tool::Rotate && mouseOnFloor(app, dir, hit)) {
            scene.hoverMode = 1;
            scene.hoverPoint = hit;
            scene.hoverRadius = (app.tool == Tool::Obstacle) ? OBSTACLE_RADIUS : HEAT_SOURCE_RADIUS;
        }
    }
    return scene;
}

// ---- Window / input -------------------------------------------

static void onGlfwError(int code, const char* message) {
    std::fprintf(stderr, "GLFW error %d: %s\n", code, message);
}

static void toggleFullscreen(GLFWwindow* window) {
    if (glfwGetWindowMonitor(window)) {
        glfwSetWindowMonitor(window, nullptr, 100, 100, WINDOWED_W, WINDOWED_H, 0);
    } else {
        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
    }
}

static void onScroll(GLFWwindow* window, double /*dx*/, double dy) {
    AppState* app = (AppState*)glfwGetWindowUserPointer(window);
    app->scrollAmount += (float)dy;
}

static void onKey(GLFWwindow* window, int key, int /*scancode*/, int action, int /*mods*/) {
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    AppState* app = (AppState*)glfwGetWindowUserPointer(window);

    // Keys that may repeat while held: camera.
    switch (key) {
        case GLFW_KEY_LEFT:  app->camera.yaw -= 0.08f; return;
        case GLFW_KEY_RIGHT: app->camera.yaw += 0.08f; return;
        case GLFW_KEY_UP:    app->camera.pitch = std::min(1.45f, app->camera.pitch + 0.06f); return;
        case GLFW_KEY_DOWN:  app->camera.pitch = std::max(-0.15f, app->camera.pitch - 0.06f); return;
        case GLFW_KEY_EQUAL: case GLFW_KEY_KP_ADD:      app->scrollAmount += 1; return;
        case GLFW_KEY_MINUS: case GLFW_KEY_KP_SUBTRACT: app->scrollAmount -= 1; return;
    }
    if (action != GLFW_PRESS) return;

    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, GLFW_TRUE); break;
        case GLFW_KEY_SPACE:  app->paused = !app->paused; break;
        case GLFW_KEY_R:      resetSimulation(*app); break;
        case GLFW_KEY_F11:    app->wantFullscreenToggle = true; break;
        case GLFW_KEY_P:      app->wantScreenshot = true; break;
        case GLFW_KEY_T:      app->sim.windTunnel = !app->sim.windTunnel; break;
        case GLFW_KEY_V:      app->sim.vorticityConfinement = !app->sim.vorticityConfinement; break;
        case GLFW_KEY_N:      app->sim.noSlip = !app->sim.noSlip; break;
        case GLFW_KEY_C:      clearAllTools(*app); break;
        case GLFW_KEY_Q:      app->tool = Tool::Rotate; break;
        case GLFW_KEY_W:      app->tool = Tool::Pour; break;
        case GLFW_KEY_E:      app->tool = Tool::Stir; break;
        case GLFW_KEY_A:      app->tool = Tool::Heater; break;
        case GLFW_KEY_S:      app->tool = Tool::Cooler; break;
        case GLFW_KEY_D:      app->tool = Tool::Obstacle; break;
        default:
            if (key >= GLFW_KEY_1 && key < GLFW_KEY_1 + FLUID_TYPE_COUNT) {
                selectFluid(*app, key - GLFW_KEY_1);
            }
            break;
    }
}

// Apply the mouse to the camera and the fluid.
static void handleViewMouse(GLFWwindow* window, AppState& app, const Layout& L,
                            float mouseX, float mouseY) {
    const ViewArea& f = L.fluid;
    bool leftDown  = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)  == GLFW_PRESS;
    bool rightDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    bool leftClick  = leftDown && !app.leftWasDown;
    bool rightClick = rightDown && !app.rightWasDown;
    bool inView = mouseX >= f.x && mouseX < f.x + f.size && mouseY >= f.y && mouseY < f.y + f.size;
    bool freeMouse = !app.ui.isDraggingSlider();

    // Zoom (scroll wheel or +/-), only when not over the panels.
    if (app.scrollAmount != 0.0f) {
        app.camera.distance = std::clamp(app.camera.distance * std::pow(0.9f, app.scrollAmount), 1.3f, 5.0f);
        app.scrollAmount = 0.0f;
    }

    // Start of a drag inside the view.
    if (inView && freeMouse && (leftClick || rightClick)) {
        app.showHint = false;
        app.rotating = rightClick || app.tool == Tool::Rotate;
        app.strokeActive = leftClick && !app.rotating;
        Vec3 dir = mouseRay(app, f, mouseX, mouseY);
        app.lastStrokePoint = mouseInBox(app, dir);

        // Click tools act once, on the press.
        Vec3 floor;
        if (leftClick && !app.rotating && mouseOnFloor(app, dir, floor)) {
            if (app.tool == Tool::Heater || app.tool == Tool::Cooler) {
                float temperature = (app.tool == Tool::Heater) ? HEATER_TEMPERATURE : COOLER_TEMPERATURE;
                // A little above the floor, so it heats the fluid around it.
                Vec3 c = {floor.x, HEAT_SOURCE_RADIUS * 0.6f, floor.z};
                toggleBallAt(app, app.heatSources, MAX_HEAT_SOURCES, {c, HEAT_SOURCE_RADIUS, temperature});
            } else if (app.tool == Tool::Obstacle) {
                // Gases: a ball floating in the middle. Liquids: resting on the floor.
                float height = FLUID_TYPES[app.fluidIndex].isGas ? 0.5f : OBSTACLE_RADIUS;
                toggleBallAt(app, app.obstacles, MAX_OBSTACLES,
                             {{floor.x, height, floor.z}, OBSTACLE_RADIUS, 0.0f});
            }
        }
    }
    if (!leftDown && !rightDown) {
        app.rotating = false;
        app.strokeActive = false;
    }

    // Rotate: horizontal mouse motion turns around, vertical tilts.
    if (app.rotating) {
        app.camera.yaw -= (mouseX - app.lastMouseX) * 0.008f;
        app.camera.pitch = std::clamp(app.camera.pitch + (mouseY - app.lastMouseY) * 0.006f, -0.15f, 1.45f);
    }

    // Pour / stir along the drag.
    if (app.strokeActive && (app.tool == Tool::Pour || app.tool == Tool::Stir)) {
        Vec3 p = mouseInBox(app, mouseRay(app, f, mouseX, mouseY));
        Vec3 last = app.lastStrokePoint;
        float cells = (float)(app.gridSize - 2);
        // Mouse velocity: world units per second -> cells per second.
        Vec3 velocity = (p - last) * (cells / SIM_DT);
        float distance = std::sqrt(dot(p - last, p - last));
        int count = std::max(1, (int)std::ceil(distance / (SPLAT_RADIUS * 0.5f)));
        float amount = (app.tool == Tool::Pour) ? POUR_PER_FRAME / count : 0.0f;
        float temperature = FLUID_TYPES[app.fluidIndex].temperature;
        for (int i = 1; i <= count; ++i) {
            Vec3 q = last + (p - last) * ((float)i / count);
            app.sim.addSplat(worldToGrid(app, q.x), worldToGrid(app, q.y), worldToGrid(app, q.z),
                             velocity.x, velocity.y, velocity.z, amount, temperature,
                             worldToCells(app, SPLAT_RADIUS));
        }
        app.lastStrokePoint = p;
    }

    app.lastMouseX = mouseX;
    app.lastMouseY = mouseY;
    app.leftWasDown = leftDown;
    app.rightWasDown = rightDown;
}

// ---- Main -----------------------------------------------------

static std::string timestampedFileName() {
    char buf[64];
    std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "fluidlab3d_%Y%m%d_%H%M%S.png", std::localtime(&now));
    return buf;
}

int main(int argc, char** argv) {
    bool startWindowed = false;
    int startFluid = 5;   // smoke: shows off 3D best
    int startGrid = DEFAULT_GRID;
    const char* screenshotAndQuit = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--windowed") == 0) {
            startWindowed = true;
        } else if (std::strcmp(argv[i], "--fluid") == 0 && i + 1 < argc) {
            startFluid = std::clamp(std::atoi(argv[++i]) - 1, 0, FLUID_TYPE_COUNT - 1);
        } else if (std::strcmp(argv[i], "--grid") == 0 && i + 1 < argc) {
            startGrid = std::clamp(std::atoi(argv[++i]), 16, 96);
        } else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) {
            screenshotAndQuit = argv[++i];
        } else {
            std::printf("Usage: fluidlab3d [--windowed] [--fluid 1-6] [--grid 32|48|64] [--screenshot FILE.png]\n");
            return 1;
        }
    }

    glfwSetErrorCallback(onGlfwError);
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialise GLFW\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    GLFWwindow* window = nullptr;
    if (startWindowed) {
        window = glfwCreateWindow(WINDOWED_W, WINDOWED_H, "Fluid Lab 3D", nullptr, nullptr);
    } else {
        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        window = glfwCreateWindow(mode->width, mode->height, "Fluid Lab 3D", monitor, nullptr);
    }
    if (!window) {
        std::fprintf(stderr, "Failed to create window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    if (!gladLoadGL(glfwGetProcAddress)) {
        std::fprintf(stderr, "Failed to load OpenGL functions\n");
        return 1;
    }
    std::printf("OpenGL %s on %s\n", glGetString(GL_VERSION), glGetString(GL_RENDERER));

    AppState app;
    app.gridSize = startGrid;
    app.sim.init(startGrid, startGrid, startGrid);
    app.sim.vorticityStrength = VORTICITY_STRENGTH;
    if (!app.renderer.init(startGrid, startGrid, startGrid) || !app.ui.init()) {
        std::fprintf(stderr, "Renderer setup failed\n");
        return 1;
    }
    selectFluid(app, startFluid);
    std::printf("Grid %d^3, simulating on %d CPU threads\n", startGrid, app.sim.threadCount());

    glfwSetWindowUserPointer(window, &app);
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);

    double fpsTimer = glfwGetTime();
    int framesCounted = 0;
    double simTimeTotal = 0.0;
    int frameNumber = 0;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        if (app.wantFullscreenToggle) {
            toggleFullscreen(window);
            app.wantFullscreenToggle = false;
        }

        int fbW, fbH, winW, winH;
        glfwGetFramebufferSize(window, &fbW, &fbH);
        glfwGetWindowSize(window, &winW, &winH);
        if (fbW == 0 || fbH == 0 || winW == 0 || winH == 0) {
            glfwWaitEvents();
            continue;
        }
        double cursorX, cursorY;
        glfwGetCursorPos(window, &cursorX, &cursorY);
        float mouseX = (float)(cursorX * fbW / winW);
        float mouseY = (float)(cursorY * fbH / winH);
        bool leftDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        bool leftClicked = leftDown && !app.leftWasDown;
        if (screenshotAndQuit) {   // ignore the mouse in screenshot mode
            mouseX = mouseY = -1000.0f;
            leftDown = leftClicked = false;
        }

        Layout layout = computeLayout(fbW, fbH);
        const ViewArea& f = layout.fluid;
        bool mouseInView = mouseX >= f.x && mouseX < f.x + f.size && mouseY >= f.y && mouseY < f.y + f.size;
        if (!mouseInView) app.scrollAmount = 0.0f;   // scrolling over the panels does nothing

        // 1) Panels
        app.ui.beginFrame(fbW, fbH, mouseX, mouseY, leftDown, leftClicked);
        buildLeftPanel(app, layout);
        buildRightPanel(app, layout);

        // 2) Mouse in the view -> camera and fluid
        if (!screenshotAndQuit) handleViewMouse(window, app, layout, mouseX, mouseY);

        // 3) Simulate
        if (!app.paused) {
            double t0 = glfwGetTime();
            app.sim.step(SIM_DT);
            simTimeTotal += glfwGetTime() - t0;
        }

        // 4) Draw: the 3D view, then the interface on top.
        app.renderer.upload(app.sim.concentration().values, app.sim.temperature().values);
        Scene3D scene = makeScene(app, f, mouseX, mouseY, mouseInView);
        app.renderer.draw(fbW, fbH, f, app.camera, scene);
        buildViewOverlay(app, layout);
        app.ui.render();

        frameNumber++;
        if (app.wantScreenshot) {
            saveScreenshot(timestampedFileName(), fbW, fbH);
            app.wantScreenshot = false;
        }
        if (screenshotAndQuit && frameNumber == 30) {
            saveScreenshot(screenshotAndQuit, fbW, fbH);
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        }
        glfwSwapBuffers(window);

        framesCounted++;
        double now = glfwGetTime();
        if (now - fpsTimer >= 0.5) {
            app.shownFps = (float)(framesCounted / (now - fpsTimer));
            app.shownSimMs = (float)(1000.0 * simTimeTotal / framesCounted);
            app.shownMaxSpeed = speedToReal(app.sim.maxSpeed(), app.gridSize - 2);
            app.shownAvgTemp = app.sim.averageTemperature();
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
