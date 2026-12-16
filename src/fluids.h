// ---------------------------------------------------------------
// fluids.h - the fluids you can choose, with their REAL properties,
// and how those real values are converted into simulation units.
// ---------------------------------------------------------------
#pragma once

// ---- Scaling: real world <-> simulation -----------------------
//
// The simulation thinks in "cells" and "seconds". We decide that the
// whole box is BOX_SIZE_METERS wide. Then one cell is
//     cellSize = BOX_SIZE_METERS / number of cells     (in metres)
//
// Kinematic viscosity has units m^2/s. To turn it into cells^2/s we
// divide by cellSize^2 (because 1 m^2 = 1/cellSize^2 cells^2).
// Speeds (m/s) become cells/s by dividing by cellSize, and
// accelerations (m/s^2, like gravity) become cells/s^2 the same way.

const float BOX_SIZE_METERS = 1.0f;

// Earth's gravity, m/s^2.
const float GRAVITY_REAL = 9.81f;

// Room temperature: the box starts at this, and the walls slowly pull
// everything back toward it.
const float ROOM_TEMPERATURE = 20.0f;   // degrees Celsius

inline float cellSizeMeters(int gridCells) {
    return BOX_SIZE_METERS / gridCells;
}

// Real kinematic viscosity (m^2/s) -> simulation viscosity (cells^2/s).
inline float viscosityToSim(float viscosityReal, int gridCells) {
    float h = cellSizeMeters(gridCells);
    return viscosityReal / (h * h);
}

// Real acceleration (m/s^2) -> simulation acceleration (cells/s^2).
inline float accelerationToSim(float accelerationReal, int gridCells) {
    return accelerationReal / cellSizeMeters(gridCells);
}

// Real speed (m/s) -> simulation speed (cells/s).
inline float speedToSim(float metersPerSecond, int gridCells) {
    return metersPerSecond / cellSizeMeters(gridCells);
}

// Simulation speed (cells/s) -> real speed (m/s).
inline float speedToReal(float speedCellsPerSecond, int gridCells) {
    return speedCellsPerSecond * cellSizeMeters(gridCells);
}

// ---- The fluid table ------------------------------------------

struct FluidType {
    const char* name;
    bool isGas;              // liquids start as a pool at the bottom; gases start empty
    float density;           // real density at 'temperature', kg/m^3
    float viscosity;         // real KINEMATIC viscosity, m^2/s (= dynamic viscosity / density)
    float expansion;         // thermal expansion coefficient beta, 1/K
                             // (how much it expands per degree of heating)
    float temperature;       // temperature it is poured at, degrees C
    float color[3];          // red, green, blue (0..1) used to draw it
    const char* description; // one short sentence for the info panel
};

// The background gas that fills the rest of the box.
const float AIR_DENSITY = 1.2f;        // kg/m^3 at 20 C
const float AIR_VISCOSITY = 1.5e-5f;   // m^2/s
// For an ideal gas, beta = 1 / (absolute temperature) = 1 / 293 K.
const float GAS_EXPANSION = 1.0f / (ROOM_TEMPERATURE + 273.15f);

// Approximate real values at 1 atmosphere.
// Sources: standard engineering tables (e.g. Engineering Toolbox).
//  - Honey varies a lot with temperature and water content (2-10 Pa*s);
//    we use ~10 Pa*s / 1420 kg/m^3 = 7e-3 m^2/s.
//  - Steam is listed at 100 C, smoke (hot air + soot) at 50 C.
const FluidType FLUID_TYPES[] = {
    // name     gas?   density  viscosity  expansion      temp    color                   description
    { "Water",  false, 1000.0f, 1.0e-6f,   2.1e-4f,       20.0f,  {0.25f, 0.55f, 1.00f}, "Thin liquid. Pours, splashes and settles at the bottom." },
    { "Oil",    false,  910.0f, 9.0e-5f,   7.0e-4f,       20.0f,  {0.95f, 0.80f, 0.25f}, "Lighter than water and 90x more viscous. Flows calmly." },
    { "Honey",  false, 1420.0f, 7.0e-3f,   5.0e-4f,       20.0f,  {1.00f, 0.60f, 0.10f}, "Very viscous. Pours slowly and barely convects." },
    { "Air",    true,  AIR_DENSITY, AIR_VISCOSITY, GAS_EXPANSION, 20.0f, {0.70f, 0.90f, 1.00f}, "The background gas. Heat it and watch it rise." },
    { "Steam",  true,     0.6f, 2.0e-5f,   GAS_EXPANSION, 100.0f, {0.95f, 0.95f, 0.95f}, "Hot, light water vapour. Rises strongly." },
    { "Smoke",  true,     1.1f, 1.5e-5f,   GAS_EXPANSION, 50.0f,  {0.60f, 0.60f, 0.65f}, "Warm air carrying soot. Rises in swirls." },
};

const int FLUID_TYPE_COUNT = sizeof(FLUID_TYPES) / sizeof(FLUID_TYPES[0]);

// Density of a fluid at ROOM temperature.
// Liquids barely change, so we use the listed value. A gas's density
// is inversely proportional to its absolute temperature (ideal gas law),
// so hot steam at 100 C (0.6 kg/m^3) would be 0.6 * 373/293 = 0.75 kg/m^3
// at 20 C. We need this because the effect of heat is added separately
// (thermal expansion), and it must not be counted twice.
inline float densityAtRoomTemperature(const FluidType& fluid) {
    if (!fluid.isGas) return fluid.density;
    return fluid.density * (fluid.temperature + 273.15f) / (ROOM_TEMPERATURE + 273.15f);
}

// Atwood number: how strongly a fluid sinks (+) or rises (-) in air,
// from -1 (infinitely light) to +1 (infinitely heavy). It is the
// number that sets how fast one fluid falls through another.
//     A = (rho_fluid - rho_air) / (rho_fluid + rho_air)
inline float atwoodNumber(const FluidType& fluid) {
    float rho = densityAtRoomTemperature(fluid);
    return (rho - AIR_DENSITY) / (rho + AIR_DENSITY);
}
