// ---------------------------------------------------------------
// fluid.cpp - the simulation steps.
//
// One frame (FluidSim::step):
//   0. mouse forces are added by the app beforehand (addSplat)
//   1. diffuse velocity  - viscosity smooths out speed differences
//   then, once per sub-step (usually 1, liquids need 2):
//   2. forces: heaters/coolers change temperature, buoyancy pushes
//      heavy/cold fluid down and light/hot fluid up, fans push,
//      vorticity confinement (optional) strengthens swirls
//   3. advect velocity   - the flow carries itself along
//   4. project           - make the flow incompressible (pressure)
//   5. advect concentration and temperature - the flow carries them
// ---------------------------------------------------------------
#include "fluid.h"

#include <algorithm>
#include <cmath>
#include <utility>

// ======================= Field2D ===============================

void Field2D::resize(int w, int h) {
    width = w;
    height = h;
    values.assign(w * h, 0.0f);
}

void Field2D::fill(float value) {
    std::fill(values.begin(), values.end(), value);
}

float Field2D::sample(float x, float y) const {
    // Keep the point inside the grid (at least half a cell from the edge).
    x = std::clamp(x, 0.5f, width - 1.5f);
    y = std::clamp(y, 0.5f, height - 1.5f);

    // The cell to the bottom-left of the point, and how far the point
    // is toward the next cell (0..1) in each direction.
    int x0 = (int)x;
    int y0 = (int)y;
    float tx = x - x0;
    float ty = y - y0;

    // Blend the 4 surrounding cells: first along x, then along y.
    float bottom = at(x0, y0)     * (1 - tx) + at(x0 + 1, y0)     * tx;
    float top    = at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx;
    return bottom * (1 - ty) + top * ty;
}

// ======================= FluidSim ==============================

void FluidSim::init(int w, int h) {
    gridW = w;
    gridH = h;
    for (Field2D* f : {&velX, &velY, &velXTemp, &velYTemp,
                       &concentrationField, &temperatureField, &scalarTemp,
                       &pressure, &pressureTemp, &divergence,
                       &buoyancy, &hydrostatic,
                       &viscosityA, &diffuseOld, &diffuseNext, &curl}) {
        f->resize(w, h);
    }
    solid.assign(w * h, 0);
    solidCells.clear();
    reset();
}

void FluidSim::reset() {
    for (Field2D* f : {&velX, &velY, &concentrationField, &pressure}) {
        f->fill(0.0f);
    }
    temperatureField.fill(ambientTemperature);
}

// ---- Obstacles -------------------------------------------------

void FluidSim::paintSolid(float cx, float cy, float radius, bool makeSolid) {
    int xMin = std::max(1, (int)(cx - radius)), xMax = std::min(gridW - 2, (int)(cx + radius) + 1);
    int yMin = std::max(1, (int)(cy - radius)), yMax = std::min(gridH - 2, (int)(cy + radius) + 1);
    for (int y = yMin; y <= yMax; ++y) {
        for (int x = xMin; x <= xMax; ++x) {
            if (std::hypot(x - cx, y - cy) > radius) continue;
            solid[y * gridW + x] = makeSolid ? 1 : 0;
            // A cell that just changed starts with still fluid.
            velX.at(x, y) = 0.0f;
            velY.at(x, y) = 0.0f;
        }
    }
    updateSolidList();
}

void FluidSim::clearObstacles() {
    std::fill(solid.begin(), solid.end(), 0);
    updateSolidList();
}

void FluidSim::updateSolidList() {
    solidCells.clear();
    for (int i = 0; i < (int)solid.size(); ++i) {
        if (solid[i]) solidCells.push_back(i);
    }
}

void FluidSim::fillBottom(float fraction) {
    int topRow = (int)(fraction * gridH);
    for (int y = 0; y < topRow; ++y) {
        for (int x = 0; x < gridW; ++x) {
            concentrationField.at(x, y) = 1.0f;
        }
    }
}

void FluidSim::addSplat(float cx, float cy, float splatVelX, float splatVelY,
                        float amount, float splatTemperature, float radius) {
    // Only visit cells near the splat (2 radii is far enough to be ~0).
    int reach = (int)std::ceil(radius * 2);
    int xMin = std::max(1, (int)cx - reach), xMax = std::min(gridW - 2, (int)cx + reach);
    int yMin = std::max(1, (int)cy - reach), yMax = std::min(gridH - 2, (int)cy + reach);

    for (int y = yMin; y <= yMax; ++y) {
        for (int x = xMin; x <= xMax; ++x) {
            float dx = x - cx;
            float dy = y - cy;
            // Gaussian bump: 1 at the center, fading smoothly to 0.
            float weight = std::exp(-(dx * dx + dy * dy) / (radius * radius));

            // Blend the fluid's velocity toward the mouse velocity, like a
            // spoon dragging the fluid next to it. (Blending instead of
            // adding means holding the mouse still never builds up speed.)
            velX.at(x, y) += weight * (splatVelX - velX.at(x, y));
            velY.at(x, y) += weight * (splatVelY - velY.at(x, y));

            if (amount > 0.0f) {
                // Pour in some of the chosen fluid (at most 1 = cell full),
                // bringing its own temperature with it.
                float added = std::min(weight * amount, 1.0f - concentrationField.at(x, y));
                concentrationField.at(x, y) += added;
                temperatureField.at(x, y) += weight * (splatTemperature - temperatureField.at(x, y));
            }
        }
    }
}

// ---- Sub-steps ------------------------------------------------
//
// Buoyancy makes waves on the surface of a liquid. The fastest wave the
// grid can hold (2 cells long) wobbles with angular frequency
//     omega = sqrt(gravity * |A| * pi)        (A = Atwood number)
// A time step must be shorter than about 1/omega to follow it; with
// longer steps the wave isn't followed, it GROWS, and the pool erupts.
// For water at real gravity omega * (1/60 s) = 1.5, so liquids need 2
// sub-steps per frame. Gases (A near 0) need just 1.

int FluidSim::substepsNeeded(float dt) const {
    const float pi = 3.14159265f;
    float omega = std::sqrt(gravity * std::fabs(atwood) * pi);
    int n = (int)std::ceil(omega * dt);
    return std::clamp(n, 1, maxSubsteps);
}

void FluidSim::step(float dt) {
    // Viscosity once per frame: it is solved implicitly, which stays
    // stable for any step length - and it is the slow part for honey.
    diffuseVelocity(dt);

    int substeps = substepsNeeded(dt);
    lastSubsteps = substeps;
    float subDt = dt / substeps;

    for (int i = 0; i < substeps; ++i) {
        // Forces
        applyHeatSources(subDt);
        addBuoyancy(subDt);
        applyFans(subDt);
        addVorticityConfinement(subDt);
        // Move and correct the velocity
        advectVelocity(subDt);
        project();
        // The (incompressible) flow carries the fluid and its heat.
        advectScalar(concentrationField, scalarTemp, subDt);
        std::swap(concentrationField, scalarTemp);
        setBoundary(concentrationField, BoundaryType::Concentration);

        advectScalar(temperatureField, scalarTemp, subDt);
        std::swap(temperatureField, scalarTemp);
        setBoundary(temperatureField, BoundaryType::Temperature);
    }
}

// ---- Step 2a: heaters, coolers and the walls ------------------
//
// A heater pulls nearby cells toward its temperature (strongest at its
// center). Separately, the box slowly loses heat through its walls, so
// everything drifts back toward room temperature (Newton's law of
// cooling: the further from room temperature, the faster it cools).
// Without that, a closed box with a heater would heat up forever.

void FluidSim::applyHeatSources(float dt) {
    for (const HeatSource& source : heatSources) {
        float r = source.radius;
        int xMin = std::max(1, (int)(source.x - r)), xMax = std::min(gridW - 2, (int)(source.x + r));
        int yMin = std::max(1, (int)(source.y - r)), yMax = std::min(gridH - 2, (int)(source.y + r));
        float pull = std::min(1.0f, heaterStrength * dt);
        for (int y = yMin; y <= yMax; ++y) {
            for (int x = xMin; x <= xMax; ++x) {
                float d = std::hypot(x - source.x, y - source.y);
                if (d > r) continue;
                float weight = 1.0f - d / r;   // 1 in the middle, 0 at the edge
                float& T = temperatureField.at(x, y);
                T += pull * weight * (source.temperature - T);
            }
        }
    }

    float cooling = std::min(1.0f, wallCoolingRate * dt);
    for (float& T : temperatureField.values) {
        T += cooling * (ambientTemperature - T);
    }
}

// ---- Step 2b: buoyancy ----------------------------------------
//
// Two separate reasons for a cell to be pushed up or down:
//
// (a) WHAT is there. A cell partly filled (concentration c) with a fluid
//     heavier than air sinks, a lighter one rises. How fast one fluid
//     falls through another is set by the Atwood number
//         A = (rho_fluid - rho_air) / (rho_fluid + rho_air):
//     water in air A ~ 1 (falls at nearly full gravity), steam A ~ -0.23.
//         acceleration = -gravity * A * c
//
// (b) HOW HOT it is. Heating makes a fluid expand, so the same mass
//     takes more space: it becomes lighter than its colder surroundings
//     and rises (the "Boussinesq approximation"). beta is the thermal
//     expansion coefficient; we blend between air's and the fluid's.
//         acceleration = gravity * beta * (T - ambient)
//
// HOW WE APPLY IT: we could simply push every cell up or down by its
// buoyancy. But in a still pool, gravity pulls every cell down and the
// pressure must push back EXACTLY, or the pool slowly "collapses" -
// and our pressure solver is only approximate. So we do it the way
// ocean and weather models do:
//   - For each column, add up the weight of everything above each
//     cell: the HYDROSTATIC pressure (like water pressure growing as
//     you dive deeper).
//   - A heavy column has more pressure at the bottom than a light
//     column next to it, so fluid is pushed SIDEWAYS from heavy columns
//     toward light ones. (This is what drives a sea breeze.)
//   - The pressure step (project) then turns that sideways push into
//     the right up/down motion: heavy fluid sinks, light fluid rises.
// Mathematically this gives the same flow as pushing up/down directly
// (it only removes the part that pressure would cancel anyway), but a
// flat, still pool now gets exactly zero force and stays still.
//
// This is a simplified model: it gets the direction and strength of
// sinking/rising right, but true splashing liquids need special
// "free surface" methods that are beyond this project.

void FluidSim::addBuoyancy(float dt) {
    // (1) The upward push on every cell (negative = downward).
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            float c = concentrationField.at(x, y);
            float T = temperatureField.at(x, y);
            float beta = expansionAir + c * (expansionFluid - expansionAir);

            float fromSubstance = -gravity * atwood * c;
            float fromHeat = gravity * beta * (T - ambientTemperature);
            buoyancy.at(x, y) = fromSubstance + fromHeat;
        }
    }

    // (1b) Obstacles. In a fluid at rest, pressure depends only on DEPTH:
    //      the fluid flows around an obstacle and presses on it from all
    //      sides. So for adding up weight, we treat a solid cell as if it
    //      were filled with the fluid next to it at the same height
    //      (the nearest fluid cells to its left and right).
    for (int index : solidCells) {
        int x = index % gridW;
        int y = index / gridW;
        float sum = 0.0f;
        int count = 0;
        for (int step : {-1, 1}) {
            int nx = x + step;
            while (nx >= 1 && nx <= gridW - 2 && isSolid(nx, y)) nx += step;
            if (nx >= 1 && nx <= gridW - 2) {
                sum += buoyancy.at(nx, y);
                count++;
            }
        }
        buoyancy.values[index] = (count > 0) ? sum / count : 0.0f;
    }

    // (2) Hydrostatic pressure: start at 0 at the top and go down each
    //     column, adding the weight of each cell we pass (a downward push
    //     is weight, so it INCREASES the pressure below it). Using the
    //     average of the two cells keeps the sum centered between them.
    for (int x = 1; x < gridW - 1; ++x) {
        hydrostatic.at(x, gridH - 2) = 0.0f;
        for (int y = gridH - 3; y >= 1; --y) {
            float pushBetween = 0.5f * (buoyancy.at(x, y) + buoyancy.at(x, y + 1));
            hydrostatic.at(x, y) = hydrostatic.at(x, y + 1) - pushBetween;
        }
    }
    // Walls only: inside obstacles the values computed above are already
    // right (equal pressure at equal depth), so they must not be replaced.
    setBoundary(hydrostatic, BoundaryType::Scalar, false);

    // (3) Push sideways, from high hydrostatic pressure to low.
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            float pressureDifference = 0.5f * (hydrostatic.at(x + 1, y) - hydrostatic.at(x - 1, y));
            velX.at(x, y) -= dt * pressureDifference;
        }
    }
}

// ---- Step 2c: fans --------------------------------------------
//
// Inside a fan's circle, the fluid's velocity is pulled toward the
// fan's direction times fanSpeed (strongest in the middle). Like a real
// fan: air passing through it is brought up to the fan's speed.

void FluidSim::applyFans(float dt) {
    float pull = std::min(1.0f, fanStrength * dt);
    for (const Fan& fan : fans) {
        float r = fan.radius;
        int xMin = std::max(1, (int)(fan.x - r)), xMax = std::min(gridW - 2, (int)(fan.x + r));
        int yMin = std::max(1, (int)(fan.y - r)), yMax = std::min(gridH - 2, (int)(fan.y + r));
        float targetX = fan.dirX * fanSpeed;
        float targetY = fan.dirY * fanSpeed;
        for (int y = yMin; y <= yMax; ++y) {
            for (int x = xMin; x <= xMax; ++x) {
                float d = std::hypot(x - fan.x, y - fan.y);
                if (d > r) continue;
                float weight = 1.0f - d / r;
                velX.at(x, y) += pull * weight * (targetX - velX.at(x, y));
                velY.at(x, y) += pull * weight * (targetY - velY.at(x, y));
            }
        }
    }
}

// ---- Step 2d: vorticity confinement (optional) ----------------
//
// "Vorticity" (curl) = how fast the fluid spins at each point:
//     curl = d(velY)/dx - d(velX)/dy      (+ = counter-clockwise)
// Our blending (bilinear advection) smooths away small swirls faster
// than real air would. Vorticity confinement (Fedkiw, Stam & Jensen
// 2001) finds the swirl centers and pushes AROUND them, in the
// direction they already spin, giving back the lost detail:
//   N = unit vector pointing toward stronger spin (toward the center)
//   force = strength * (N x curl)  ->  in 2D: (N.y * curl, -N.x * curl)
// It is a correction for numerical error, not new physics, so it is
// switched on/off in the interface.

void FluidSim::addVorticityConfinement(float dt) {
    if (!vorticityConfinement || vorticityStrength <= 0.0f) return;

    // (1) Curl of every cell.
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            curl.at(x, y) = 0.5f * ((velY.at(x + 1, y) - velY.at(x - 1, y))
                                  - (velX.at(x, y + 1) - velX.at(x, y - 1)));
        }
    }

    // (2) Push around the swirl centers. Skip cells touching a solid,
    //     where the wall itself creates strong (real) spin.
    for (int y = 2; y < gridH - 2; ++y) {
        for (int x = 2; x < gridW - 2; ++x) {
            if (!isFluid(x, y) || !isFluid(x - 1, y) || !isFluid(x + 1, y) ||
                !isFluid(x, y - 1) || !isFluid(x, y + 1)) continue;
            // Direction in which the spin gets stronger.
            float gx = 0.5f * (std::fabs(curl.at(x + 1, y)) - std::fabs(curl.at(x - 1, y)));
            float gy = 0.5f * (std::fabs(curl.at(x, y + 1)) - std::fabs(curl.at(x, y - 1)));
            float length = std::sqrt(gx * gx + gy * gy) + 1e-6f;
            float nx = gx / length, ny = gy / length;
            float w = curl.at(x, y);
            velX.at(x, y) += dt * vorticityStrength * ny * w;
            velY.at(x, y) -= dt * vorticityStrength * nx * w;
        }
    }
}

// ---- Step 3 (and 5): advection (semi-Lagrangian) ----------------------
//
// For each cell we ask: "where was the fluid that is here now, one
// time step ago?" We follow the velocity BACKWARD for dt seconds and
// read the old value at that spot. Because we only ever read values
// that already exist, the result can never grow out of control - this
// is why the method is called "stable".

void FluidSim::advectScalar(const Field2D& source, Field2D& dest, float dt) {
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            if (isSolid(x, y)) continue;   // nothing moves inside an obstacle
            float fromX = x - dt * velX.at(x, y);
            float fromY = y - dt * velY.at(x, y);
            dest.at(x, y) = source.sample(fromX, fromY);
        }
    }
}

void FluidSim::advectVelocity(float dt) {
    // The velocity carries itself. Both components must be traced with
    // the OLD velocity, so write into the temp fields and swap after.
    advectScalar(velX, velXTemp, dt);
    advectScalar(velY, velYTemp, dt);
    std::swap(velX, velXTemp);
    std::swap(velY, velYTemp);
    setBoundary(velX, BoundaryType::VelocityX);
    setBoundary(velY, BoundaryType::VelocityY);
}

// ---- Step 1: viscosity (diffusion of velocity) ---------------
//
// Physics: du/dt = viscosity * laplacian(u).
// The laplacian compares a cell with its 4 neighbors, so viscosity
// pulls each cell's velocity toward the average of its neighbors:
// fast layers drag slow layers along, slow layers hold fast ones back.
// A fluid moving all at the same speed is NOT slowed down - only
// differences in speed are smoothed out. That is real viscosity.
//
// The simple "explicit" update  new = old + dt * viscosity * laplacian(old)
// blows up when viscosity * dt is large (honey!). Instead we solve the
// "implicit" version (Stam 1999): find the NEW velocity such that
//     new - dt * viscosity * laplacian(new) = old
// Written out per cell (cell size = 1), with a = viscosity * dt:
//     new * (1 + 4a) - a * (sum of 4 neighbors of new) = old
//     new = (old + a * sum of 4 neighbors) / (1 + 4a)
// and we solve it with Jacobi iterations, like the pressure.
//
// The viscosity of each cell depends on what is in it: a cell full of
// honey is thick, a cell of air is thin, a mix is in between.

void FluidSim::diffuseVelocity(float dt) {
    // a = viscosity * dt for every cell, blended by concentration.
    float maxA = 0.0f;
    for (size_t i = 0; i < viscosityA.values.size(); ++i) {
        float c = concentrationField.values[i];
        float viscosity = viscosityAir + c * (viscosityFluid - viscosityAir);
        viscosityA.values[i] = viscosity * dt;
        maxA = std::max(maxA, viscosityA.values[i]);
    }

    lastViscosityIterations = 0;
    if (maxA <= 0.0f) return;

    // How many iterations are needed? Each Jacobi pass shrinks the
    // remaining error by about  4a / (1 + 4a). We want the error down
    // to 1%, so we need n passes with  (4a / (1 + 4a))^n = 0.01.
    // Thin fluids (tiny a) need 1 pass, honey needs many. We use the
    // thickest cell, so every cell gets enough passes.
    float shrinkPerPass = 4.0f * maxA / (1.0f + 4.0f * maxA);
    int iterations = (int)std::ceil(std::log(0.01f) / std::log(shrinkPerPass));
    iterations = std::clamp(iterations, 1, maxViscosityIterations);
    lastViscosityIterations = iterations;

    diffuseComponent(velX, BoundaryType::VelocityX, iterations);
    diffuseComponent(velY, BoundaryType::VelocityY, iterations);
}

void FluidSim::diffuseComponent(Field2D& field, BoundaryType type, int iterations) {
    diffuseOld = field;   // the velocity before diffusion (right-hand side)
    // 'field' itself is the starting guess for the new velocity.
    for (int iter = 0; iter < iterations; ++iter) {
        for (int y = 1; y < gridH - 1; ++y) {
            for (int x = 1; x < gridW - 1; ++x) {
                float a = viscosityA.at(x, y);
                float neighbors = field.at(x - 1, y) + field.at(x + 1, y)
                                + field.at(x, y - 1) + field.at(x, y + 1);
                diffuseNext.at(x, y) = (diffuseOld.at(x, y) + a * neighbors) / (1.0f + 4.0f * a);
            }
        }
        std::swap(field, diffuseNext);
        setBoundary(field, type);
    }
}

// ---- Step 4: pressure projection ------------------------------
//
// Fluids here can't be squashed: whatever flows into a cell must flow
// out. "Divergence" measures how much a cell is a source (+) or sink (-).
// We find a pressure field whose push exactly cancels the divergence,
// then subtract that push from the velocity.
//
// Note: the real equation has dt and density in it. We fold them into
// "pressure" here (it is really pressure * dt / density), which keeps
// the code short and doesn't change the resulting flow.

void FluidSim::project() {
    // (a) Divergence = outflow - inflow, using the neighbors on each side.
    //     Cells are 1 unit wide, and the neighbors are 2 cells apart, hence 0.5.
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            divergence.at(x, y) = 0.5f * (velX.at(x + 1, y) - velX.at(x - 1, y)
                                        + velY.at(x, y + 1) - velY.at(x, y - 1));
        }
    }
    setBoundary(divergence, BoundaryType::Scalar);

    // (b) Solve for pressure. The equation is: laplacian(p) = divergence,
    //     i.e. (sum of 4 neighbors - 4 * p) = divergence.
    //     Jacobi iteration: repeatedly set each cell to
    //         p = (sum of 4 neighbors - divergence) / 4
    //     Each pass spreads information one cell further; after enough
    //     passes the values settle on the answer.
    //     We start from last frame's pressure ("warm start"): it is usually
    //     close to this frame's answer, so fewer iterations are needed.
    //     (This matters a lot for a liquid pool: the pressure that holds
    //     it up against gravity is the same every frame.)
    for (int iter = 0; iter < pressureIterations; ++iter) {
        for (int y = 1; y < gridH - 1; ++y) {
            for (int x = 1; x < gridW - 1; ++x) {
                float neighbors = pressure.at(x - 1, y) + pressure.at(x + 1, y)
                                + pressure.at(x, y - 1) + pressure.at(x, y + 1);
                pressureTemp.at(x, y) = (neighbors - divergence.at(x, y)) * 0.25f;
            }
        }
        std::swap(pressure, pressureTemp);
        setBoundary(pressure, BoundaryType::Pressure);
    }

    // (c) Fluid is pushed from high pressure toward low pressure:
    //     velocity -= gradient of pressure.
    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            velX.at(x, y) -= 0.5f * (pressure.at(x + 1, y) - pressure.at(x - 1, y));
            velY.at(x, y) -= 0.5f * (pressure.at(x, y + 1) - pressure.at(x, y - 1));
        }
    }
    setBoundary(velX, BoundaryType::VelocityX);
    setBoundary(velY, BoundaryType::VelocityY);
}

// ---- Walls ----------------------------------------------------
//
// The outer ring of cells is the container wall. We set those cells
// so that the value exactly AT the wall (halfway between the wall cell
// and its inside neighbor) is what physics wants:
//  - velocity going INTO the wall: wall cell = minus its neighbor,
//    so the average at the wall is zero -> no flow through the wall.
//  - velocity ALONG the wall:
//      no-slip   (real walls): minus its neighbor -> fluid touching the
//                wall stands still (it "sticks"). This creates a slow
//                boundary layer that can peel off as swirls.
//      free-slip (idealized):  copy of its neighbor -> fluid slides along.
//  - everything else (temperature, concentration, pressure): copy of
//    its neighbor, so nothing flows through the wall.
//
// Wind tunnel: the left wall becomes an INLET (air comes in at fanSpeed,
// at room temperature, carrying thin smoke streaks so you can see the
// flow) and the right wall an OUTLET (fluid leaves freely; the pressure
// there is 0, like an opening to the outside).

void FluidSim::setBoundary(Field2D& f, BoundaryType type, bool includeObstacles) {
    bool isVelX = (type == BoundaryType::VelocityX);
    bool isVelY = (type == BoundaryType::VelocityY);
    float along = noSlip ? -1.0f : 1.0f;   // rule for velocity along a wall

    // Left and right walls.
    for (int y = 1; y < gridH - 1; ++y) {
        float& left  = f.at(0, y);
        float& right = f.at(gridW - 1, y);
        float leftIn  = f.at(1, y);
        float rightIn = f.at(gridW - 2, y);

        if (windTunnel) {
            // Inlet
            if (isVelX)                                   left = fanSpeed;
            else if (isVelY)                              left = 0.0f;
            else if (type == BoundaryType::Concentration) left = (streaksInWind && y % 16 < 2) ? 1.0f : 0.0f;
            else if (type == BoundaryType::Temperature)   left = ambientTemperature;
            else                                          left = leftIn;
            // Outlet
            if (type == BoundaryType::Pressure) right = -rightIn;   // pressure 0 at the opening
            else                                right = rightIn;
        } else {
            float sign = isVelX ? -1.0f : (isVelY ? along : 1.0f);
            left  = sign * leftIn;
            right = sign * rightIn;
        }
    }
    // Bottom and top walls.
    for (int x = 1; x < gridW - 1; ++x) {
        float sign = isVelY ? -1.0f : (isVelX ? along : 1.0f);
        f.at(x, 0)         = sign * f.at(x, 1);
        f.at(x, gridH - 1) = sign * f.at(x, gridH - 2);
    }
    // Corners touch two walls: use the average of their two neighbors.
    f.at(0, 0)                 = 0.5f * (f.at(1, 0) + f.at(0, 1));
    f.at(gridW - 1, 0)         = 0.5f * (f.at(gridW - 2, 0) + f.at(gridW - 1, 1));
    f.at(0, gridH - 1)         = 0.5f * (f.at(1, gridH - 1) + f.at(0, gridH - 2));
    f.at(gridW - 1, gridH - 1) = 0.5f * (f.at(gridW - 2, gridH - 1) + f.at(gridW - 1, gridH - 2));

    if (includeObstacles) setObstacleBoundary(f, type);
}

// ---- Obstacle surfaces ----------------------------------------
//
// The same rules as the walls, for solid cells next to fluid. Each
// fluid neighbor contributes its value either MIRRORED (sign flipped)
// or COPIED, and we take the average:
//  - velocity pointing into the surface (the x-velocity of a neighbor
//    to the left/right, the y-velocity of one below/above): mirrored,
//    so nothing flows into the obstacle.
//  - velocity along the surface: mirrored for no-slip (sticks),
//    copied for free-slip (slides).
//  - temperature, concentration, pressure: copied.
// Solid cells deep inside an obstacle (no fluid neighbors) have
// velocity 0.

void FluidSim::setObstacleBoundary(Field2D& f, BoundaryType type) {
    bool isVelX = (type == BoundaryType::VelocityX);
    bool isVelY = (type == BoundaryType::VelocityY);
    bool isVelocity = isVelX || isVelY;
    float along = noSlip ? -1.0f : 1.0f;

    for (int index : solidCells) {
        int x = index % gridW;
        int y = index / gridW;
        float sum = 0.0f;
        int count = 0;

        // Neighbors to the left/right: x-velocity points into the surface.
        for (int dx : {-1, 1}) {
            if (!isFluid(x + dx, y)) continue;
            float sign = isVelX ? -1.0f : (isVelY ? along : 1.0f);
            sum += sign * f.at(x + dx, y);
            count++;
        }
        // Neighbors below/above: y-velocity points into the surface.
        for (int dy : {-1, 1}) {
            if (!isFluid(x, y + dy)) continue;
            float sign = isVelY ? -1.0f : (isVelX ? along : 1.0f);
            sum += sign * f.at(x, y + dy);
            count++;
        }

        if (count > 0)       f.values[index] = sum / count;
        else if (isVelocity) f.values[index] = 0.0f;
    }
}

// ---- Numbers for the stats panel ------------------------------

float FluidSim::averageTemperature() const {
    double sum = 0.0;
    int count = 0;
    for (int y = 1; y < gridH - 1; ++y)
        for (int x = 1; x < gridW - 1; ++x)
            if (!isSolid(x, y)) { sum += temperatureField.at(x, y); count++; }
    return count > 0 ? (float)(sum / count) : ambientTemperature;
}

float FluidSim::maxTemperature() const {
    float m = ambientTemperature;
    for (int y = 1; y < gridH - 1; ++y)
        for (int x = 1; x < gridW - 1; ++x)
            if (!isSolid(x, y)) m = std::max(m, temperatureField.at(x, y));
    return m;
}

float FluidSim::minTemperature() const {
    float m = ambientTemperature;
    for (int y = 1; y < gridH - 1; ++y)
        for (int x = 1; x < gridW - 1; ++x)
            if (!isSolid(x, y)) m = std::min(m, temperatureField.at(x, y));
    return m;
}
