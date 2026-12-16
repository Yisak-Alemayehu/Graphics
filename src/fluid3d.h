// ---------------------------------------------------------------
// fluid3d.h - the 3D fluid simulation (Milestone 9).
//
// Exactly the same method as the 2D version (fluid.h / fluid.cpp,
// Stam's "Stable Fluids"), with a third axis:
//   x = right, y = UP, z = toward the viewer (at the start).
// Each cell now has 6 neighbors (left/right, down/up, back/front)
// instead of 4, so in the formulas "4" becomes "6".
//
// The grid is much coarser (64 cells across instead of 256): a 64^3
// box already has 262,144 cells, 4x the 2D grid. The loops are split
// across all CPU threads (parallel.h) to keep 30+ FPS.
//
// Units: lengths in cells, time in seconds, temperature in degrees C.
// ---------------------------------------------------------------
#pragma once

#include "parallel.h"

#include <vector>

// A 3D grid of numbers, one per cell.
struct Field3D {
    int width = 0, height = 0, depth = 0;
    std::vector<float> values;   // x fastest, then y, then z

    void resize(int w, int h, int d);
    void fill(float value);

    int index(int x, int y, int z) const { return (z * height + y) * width + x; }
    float& at(int x, int y, int z) { return values[index(x, y, z)]; }
    float  at(int x, int y, int z) const { return values[index(x, y, z)]; }

    // Value at any point between cell centers: blend the 8 nearest
    // cells ("trilinear interpolation" - bilinear, plus one more axis).
    float sample(float x, float y, float z) const;
};

// What a field holds; decides how the walls treat it.
enum class Boundary3D {
    Scalar, Pressure, Concentration, Temperature,
    VelocityX, VelocityY, VelocityZ,
};

// A heater or cooler: a ball that pulls the temperature inside it
// toward 'temperature'.
struct HeatSource3D {
    float x, y, z;       // center, in cells
    float radius;        // cells
    float temperature;   // degrees C
};

// A solid ball obstacle.
struct Sphere3D {
    float x, y, z;
    float radius;
};

class FluidSim3D {
public:
    void init(int w, int h, int d);
    // Still air at ambient temperature, none of the chosen fluid.
    // (Heat sources and obstacles are kept.)
    void reset();
    // Fill the bottom 'fraction' of the box with the chosen fluid.
    void fillBottom(float fraction);
    // Mouse: blend velocity toward (vx, vy, vz) around a point and pour
    // in 'amount' of the fluid at 'temperature' (amount 0 = stir only).
    void addSplat(float x, float y, float z, float vx, float vy, float vz,
                  float amount, float temperature, float radius);
    // Obstacles: rebuild the solid cells from the 'obstacles' list.
    // Call after changing the list.
    void rebuildSolids();

    void step(float dt);

    int width() const { return gridW; }
    int height() const { return gridH; }
    int depth() const { return gridD; }
    bool isSolid(int x, int y, int z) const { return solid[(z * gridH + y) * gridW + x] != 0; }
    const Field3D& concentration() const { return concentrationField; }
    const Field3D& temperature() const { return temperatureField; }
    const std::vector<unsigned char>& solidMask() const { return solid; }

    // Stats (fluid cells only).
    float averageTemperature() const;
    float maxTemperature() const;
    float minTemperature() const;
    float maxSpeed() const;   // cells/s

    // ---- Physical settings (simulation units), set by the app ----
    float gravity = 0.0f;
    float atwood = 0.0f;
    float expansionFluid = 0.0f, expansionAir = 0.0f;
    float viscosityFluid = 0.0f, viscosityAir = 0.0f;
    float ambientTemperature = 20.0f;
    float wallCoolingRate = 0.05f;
    float heaterStrength = 8.0f;
    float windSpeed = 0.0f;           // cells/s, wind tunnel (blows along +x)
    bool noSlip = true;
    bool windTunnel = false;
    bool streaksInWind = true;
    bool vorticityConfinement = false;
    float vorticityStrength = 0.0f;

    std::vector<HeatSource3D> heatSources;
    std::vector<Sphere3D> obstacles;

    // ---- Solver settings ----
    int pressureIterations = 30;   // enough on a 64-cell grid (2D at 256 cells needed 40)
    int maxViscosityIterations = 12;   // keeps honey fast; leaves under 3% error
    int lastViscosityIterations = 0;
    int maxSubsteps = 4;
    int lastSubsteps = 1;

    int threadCount() const { return pool.threadCount(); }

private:
    int substepsNeeded(float dt) const;
    void applyHeatSources(float dt);
    void addBuoyancy(float dt);
    void addVorticityConfinement(float dt);
    void advectVelocity(float dt);
    // Advect several fields at once: trace each cell backward ONCE and
    // read every field at that spot (count = 2 or 3 fields).
    void advectFields(const Field3D* const* sources, Field3D* const* dests, int count, float dt);
    void diffuseVelocity(float dt);
    void diffuseComponent(Field3D& field, Boundary3D type, int iterations);
    void project();
    void setBoundary(Field3D& field, Boundary3D type, bool includeObstacles = true);
    void setObstacleBoundary(Field3D& field, Boundary3D type);
    bool isFluid(int x, int y, int z) const {
        return x >= 1 && x <= gridW - 2 && y >= 1 && y <= gridH - 2 &&
               z >= 1 && z <= gridD - 2 && !isSolid(x, y, z);
    }

    // Run body(x, y, z) for every cell inside the walls, using all
    // threads (each thread takes some z-slices).
    template <typename Body>
    void forEachInteriorCell(const Body& body);
    // Faster version for the hottest loops: body(i, y, z) is called once
    // per ROW, with i = index of the row's first interior cell (x = 1);
    // the body then loops over the row itself. Neighbors of cell i are
    // i-1 / i+1 (x), i-strideY / i+strideY (y), i-strideZ / i+strideZ (z).
    template <typename Body>
    void forEachInteriorRow(const Body& body);
    int strideY = 0, strideZ = 0;

    int gridW = 0, gridH = 0, gridD = 0;
    ThreadPool pool;

    Field3D velX, velY, velZ;              // cells/s
    Field3D velXTemp, velYTemp, velZTemp;
    Field3D concentrationField;            // 0 = air, 1 = the chosen fluid
    Field3D temperatureField;              // degrees C
    Field3D scalarTemp, temperatureTemp;
    Field3D pressure, pressureTemp, divergence;
    Field3D buoyancy, hydrostatic;
    Field3D viscosityA, diffuseOld, diffuseNext;
    Field3D curlX, curlY, curlZ, curlLength;

    std::vector<unsigned char> solid;      // 1 = obstacle cell
    std::vector<int> solidCells;           // index of every solid cell
};
