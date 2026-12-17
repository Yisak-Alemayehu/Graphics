// ---------------------------------------------------------------
// fluid.h - the 2D fluid simulation ("Stable Fluids", Jos Stam 1999).
//
// The world is a grid of square cells. The outermost ring of cells
// is the solid wall of the container. The box holds background AIR
// plus some amount of a chosen FLUID (water, steam, ...).
//
// Units inside the simulation: lengths in cells, time in seconds,
// so velocity is cells/s and acceleration cells/s^2. Temperature is in
// degrees Celsius. fluids.h converts real-world values into these.
// ---------------------------------------------------------------
#pragma once

#include <vector>

// A 2D grid of numbers, one per cell (e.g. all the temperatures).
// Keeping this in one small struct means a 3D version later only
// needs a Field3D with the same functions plus a z coordinate.
struct Field2D {
    int width = 0;
    int height = 0;
    std::vector<float> values;   // row by row, starting at the bottom row

    void resize(int w, int h);
    void fill(float value);

    // Value of cell (x, y). x goes right, y goes up.
    float& at(int x, int y) { return values[y * width + x]; }
    float  at(int x, int y) const { return values[y * width + x]; }

    // Value at any point (x, y) between cell centers, found by blending
    // the 4 nearest cells ("bilinear interpolation").
    float sample(float x, float y) const;
};

// What kind of quantity a field holds. This decides how the walls
// treat it (see setBoundary in fluid.cpp).
enum class BoundaryType {
    Scalar,         // helper fields (divergence, ...): wall copies its neighbor
    Pressure,       // like Scalar, but 0 at the wind tunnel's outlet
    Concentration,  // like Scalar, but smoke streaks come in with the wind
    Temperature,    // like Scalar, but room-temperature air comes in with the wind
    VelocityX,      // horizontal velocity: must be zero through left/right walls
    VelocityY,      // vertical velocity:   must be zero through bottom/top walls
};

// A heater or cooler: pulls the temperature around (x, y) toward
// 'temperature'. Placed with the mouse.
struct HeatSource {
    float x, y;          // position, in cells
    float radius;        // size, in cells
    float temperature;   // degrees C it heats/cools toward
};

// A fan: inside its circle it pulls the fluid's velocity toward
// (dirX, dirY) * fanSpeed. Placed with the mouse.
struct Fan {
    float x, y;          // position, in cells
    float dirX, dirY;    // direction it blows (length 1)
    float radius;        // size, in cells
};

class FluidSim {
public:
    // Create a grid of w x h cells (including the wall ring).
    void init(int w, int h);

    // Still air at ambientTemperature, with none of the chosen fluid.
    // (Heat sources, fans and obstacles are kept: they are tools, not
    // part of the fluid.)
    void reset();

    // ---- Obstacles (solid cells) ----
    bool isSolid(int x, int y) const { return solid[y * gridW + x] != 0; }
    // Make all cells within 'radius' of (x, y) solid (or fluid again).
    void paintSolid(float x, float y, float radius, bool makeSolid);
    void clearObstacles();

    // Fill the bottom 'fraction' of the box with the chosen fluid
    // (used to start liquids as a pool).
    void fillBottom(float fraction);

    // Mouse interaction around point (x, y), radius in cells: drag the
    // fluid toward velocity (velX, velY) and add 'amount' of the chosen
    // fluid at 'temperature' (amount 0 = stir only).
    void addSplat(float x, float y, float velX, float velY,
                  float amount, float temperature, float radius);

    // Advance the simulation by dt seconds.
    void step(float dt);

    int width() const { return gridW; }
    int height() const { return gridH; }
    const Field2D& concentration() const { return concentrationField; }
    const Field2D& temperature() const { return temperatureField; }
    const std::vector<unsigned char>& solidMask() const { return solid; }
    // Read-only access for the view modes (views.cpp).
    const Field2D& velocityX() const { return velX; }       // cells/s
    const Field2D& velocityY() const { return velY; }       // cells/s
    // Pressure from the last projection, in cells^2/s. It is really
    // pressure * dt / density, where dt is one SUB-step (see project()).
    const Field2D& projectionPressure() const { return pressure; }
    // Hydrostatic part (weight of what is above), pressure / density in cells^2/s^2.
    const Field2D& hydrostaticPressure() const { return hydrostatic; }

    // Numbers for the stats panel.
    float averageTemperature() const;
    float maxTemperature() const;
    float minTemperature() const;

    // ---- Physical settings (simulation units) ----
    // The app sets these from the chosen fluid (see main.cpp/fluids.h).
    float gravity = 0.0f;            // cells/s^2, pulling DOWN
    float atwood = 0.0f;             // Atwood number of the fluid in air (+ sinks, - rises)
    float expansionFluid = 0.0f;     // thermal expansion of the fluid, 1/K
    float expansionAir = 0.0f;       // thermal expansion of air, 1/K
    float viscosityFluid = 0.0f;     // cells^2/s
    float viscosityAir = 0.0f;       // cells^2/s
    float ambientTemperature = 20.0f;   // degrees C
    float wallCoolingRate = 0.05f;   // per second: how fast heat leaks out of the box
    float heaterStrength = 8.0f;     // per second: how fast heaters reach their temperature
    float fanSpeed = 0.0f;           // cells/s: speed of fans AND of the wind tunnel
    float fanStrength = 10.0f;       // per second: how fast a fan brings fluid up to speed

    // Walls and obstacles: true = fluid sticks to them ("no-slip", real),
    // false = fluid slides along them ("free-slip", idealized).
    bool noSlip = true;
    // Wind tunnel: left wall blows air in at fanSpeed, right wall lets it out.
    bool windTunnel = false;
    bool streaksInWind = true;        // the wind carries thin streaks of the chosen fluid
    // Vorticity confinement: give back small swirls lost to numerical smoothing.
    bool vorticityConfinement = false;
    float vorticityStrength = 0.0f;   // set by the app (see main.cpp)

    std::vector<HeatSource> heatSources;
    std::vector<Fan> fans;

    // ---- Solver settings ----
    // Jacobi iterations for the pressure solve. More = more accurate
    // (less "squishy") but slower.
    int pressureIterations = 40;
    // Upper limit on viscosity iterations, so very thick fluids stay fast.
    int maxViscosityIterations = 50;
    // How many viscosity iterations the last step used (for display).
    int lastViscosityIterations = 0;
    // Upper limit on sub-steps per frame (see step() in fluid.cpp).
    int maxSubsteps = 4;
    // How many sub-steps the last step used (for display).
    int lastSubsteps = 1;

private:
    // How many smaller steps one frame of length dt must be split into.
    int substepsNeeded(float dt) const;

    // The steps of one frame (called by step(), in this order).
    void applyHeatSources(float dt);
    void addBuoyancy(float dt);
    void applyFans(float dt);
    void addVorticityConfinement(float dt);
    void advectVelocity(float dt);
    void advectScalar(const Field2D& source, Field2D& dest, float dt);
    void diffuseVelocity(float dt);
    void diffuseComponent(Field2D& field, BoundaryType type, int iterations);
    void project();

    // Make the wall cells obey the wall rules for this kind of field.
    // includeObstacles = also apply the rules to obstacle surfaces.
    void setBoundary(Field2D& field, BoundaryType type, bool includeObstacles = true);
    // The same for the solid cells of obstacles.
    void setObstacleBoundary(Field2D& field, BoundaryType type);
    // Inside the box and not solid?
    bool isFluid(int x, int y) const {
        return x >= 1 && x <= gridW - 2 && y >= 1 && y <= gridH - 2 && !isSolid(x, y);
    }
    // Rebuild the list of solid cells after obstacles change.
    void updateSolidList();

    int gridW = 0;
    int gridH = 0;

    Field2D velX, velY;                // fluid velocity, cells per second
    Field2D velXTemp, velYTemp;        // scratch space for advection
    Field2D concentrationField;        // 0 = only air, 1 = only the chosen fluid
    Field2D temperatureField;          // degrees C
    Field2D scalarTemp;                // scratch space for advecting the two above
    Field2D pressure, pressureTemp;
    Field2D divergence;                // net outflow of each cell
    Field2D buoyancy;                  // upward push on each cell, cells/s^2
    Field2D hydrostatic;               // weight of everything above each cell
    Field2D viscosityA;                // viscosity * dt for each cell (it depends on what's there)
    Field2D diffuseOld, diffuseNext;   // scratch space for viscosity
    Field2D curl;                      // vorticity: how fast the fluid spins at each cell

    std::vector<unsigned char> solid;  // 1 = obstacle cell, 0 = fluid (one per cell)
    std::vector<int> solidCells;       // index (y * width + x) of every solid cell
};
