// ---------------------------------------------------------------
// fluid3d.cpp - the 3D simulation steps.
//
// The steps and their order are the same as in fluid.cpp, which
// explains each one in detail. The comments here focus on what is
// different in 3D.
//
// One frame:
//   1. diffuse velocity (viscosity), then per sub-step:
//   2. forces: heaters/coolers, buoyancy, vorticity confinement
//   3. advect velocity
//   4. project (pressure: make the flow incompressible)
//   5. advect concentration and temperature
// ---------------------------------------------------------------
#include "fluid3d.h"

#include <algorithm>
#include <cmath>
#include <utility>

// ======================= Field3D ===============================

void Field3D::resize(int w, int h, int d) {
    width = w;
    height = h;
    depth = d;
    values.assign((size_t)w * h * d, 0.0f);
}

void Field3D::fill(float value) {
    std::fill(values.begin(), values.end(), value);
}

float Field3D::sample(float x, float y, float z) const {
    x = std::clamp(x, 0.5f, width - 1.5f);
    y = std::clamp(y, 0.5f, height - 1.5f);
    z = std::clamp(z, 0.5f, depth - 1.5f);
    int x0 = (int)x, y0 = (int)y, z0 = (int)z;
    float tx = x - x0, ty = y - y0, tz = z - z0;

    // Bilinear blend in the slice z0 and in the slice z0+1, then blend
    // the two results along z.
    auto bilinear = [&](int zz) {
        float bottom = at(x0, y0, zz)     * (1 - tx) + at(x0 + 1, y0, zz)     * tx;
        float top    = at(x0, y0 + 1, zz) * (1 - tx) + at(x0 + 1, y0 + 1, zz) * tx;
        return bottom * (1 - ty) + top * ty;
    };
    return bilinear(z0) * (1 - tz) + bilinear(z0 + 1) * tz;
}

// ======================= FluidSim3D ============================

template <typename Body>
void FluidSim3D::forEachInteriorCell(const Body& body) {
    // Items = the interior z-slices 1 .. gridD-2.
    pool.parallelFor(gridD - 2, [&](int begin, int end) {
        for (int z = begin + 1; z < end + 1; ++z)
            for (int y = 1; y < gridH - 1; ++y)
                for (int x = 1; x < gridW - 1; ++x)
                    body(x, y, z);
    });
}

template <typename Body>
void FluidSim3D::forEachInteriorRow(const Body& body) {
    pool.parallelFor(gridD - 2, [&](int begin, int end) {
        for (int z = begin + 1; z < end + 1; ++z)
            for (int y = 1; y < gridH - 1; ++y)
                body((z * gridH + y) * gridW + 1, y, z);
    });
}

void FluidSim3D::init(int w, int h, int d) {
    gridW = w;
    gridH = h;
    gridD = d;
    strideY = w;
    strideZ = w * h;
    for (Field3D* f : {&velX, &velY, &velZ, &velXTemp, &velYTemp, &velZTemp,
                       &concentrationField, &temperatureField, &scalarTemp, &temperatureTemp,
                       &pressure, &pressureTemp, &divergence,
                       &buoyancy, &hydrostatic,
                       &viscosityA, &diffuseOld, &diffuseNext,
                       &curlX, &curlY, &curlZ, &curlLength}) {
        f->resize(w, h, d);
    }
    solid.assign((size_t)w * h * d, 0);
    solidCells.clear();
    reset();
}

void FluidSim3D::reset() {
    for (Field3D* f : {&velX, &velY, &velZ, &concentrationField, &pressure}) {
        f->fill(0.0f);
    }
    temperatureField.fill(ambientTemperature);
}

void FluidSim3D::fillBottom(float fraction) {
    int topRow = (int)(fraction * gridH);
    for (int z = 0; z < gridD; ++z)
        for (int y = 0; y < topRow; ++y)
            for (int x = 0; x < gridW; ++x)
                concentrationField.at(x, y, z) = 1.0f;
}

void FluidSim3D::rebuildSolids() {
    std::fill(solid.begin(), solid.end(), 0);
    for (const Sphere3D& s : obstacles) {
        for (int z = 1; z < gridD - 1; ++z)
            for (int y = 1; y < gridH - 1; ++y)
                for (int x = 1; x < gridW - 1; ++x) {
                    float dx = x - s.x, dy = y - s.y, dz = z - s.z;
                    if (dx * dx + dy * dy + dz * dz <= s.radius * s.radius) {
                        solid[concentrationField.index(x, y, z)] = 1;
                    }
                }
    }
    solidCells.clear();
    for (int i = 0; i < (int)solid.size(); ++i) {
        if (solid[i]) {
            solidCells.push_back(i);
            velX.values[i] = velY.values[i] = velZ.values[i] = 0.0f;
            concentrationField.values[i] = 0.0f;
        }
    }
}

void FluidSim3D::addSplat(float cx, float cy, float cz, float vx, float vy, float vz,
                          float amount, float splatTemperature, float radius) {
    int reach = (int)std::ceil(radius * 2);
    int xMin = std::max(1, (int)cx - reach), xMax = std::min(gridW - 2, (int)cx + reach);
    int yMin = std::max(1, (int)cy - reach), yMax = std::min(gridH - 2, (int)cy + reach);
    int zMin = std::max(1, (int)cz - reach), zMax = std::min(gridD - 2, (int)cz + reach);
    for (int z = zMin; z <= zMax; ++z)
        for (int y = yMin; y <= yMax; ++y)
            for (int x = xMin; x <= xMax; ++x) {
                if (isSolid(x, y, z)) continue;
                float dx = x - cx, dy = y - cy, dz = z - cz;
                float weight = std::exp(-(dx * dx + dy * dy + dz * dz) / (radius * radius));
                velX.at(x, y, z) += weight * (vx - velX.at(x, y, z));
                velY.at(x, y, z) += weight * (vy - velY.at(x, y, z));
                velZ.at(x, y, z) += weight * (vz - velZ.at(x, y, z));
                if (amount > 0.0f) {
                    float& c = concentrationField.at(x, y, z);
                    c += std::min(weight * amount, 1.0f - c);
                    float& T = temperatureField.at(x, y, z);
                    T += weight * (splatTemperature - T);
                }
            }
}

// ---- Sub-steps (same reasoning as 2D) --------------------------

int FluidSim3D::substepsNeeded(float dt) const {
    const float pi = 3.14159265f;
    float omega = std::sqrt(gravity * std::fabs(atwood) * pi);
    return std::clamp((int)std::ceil(omega * dt), 1, maxSubsteps);
}

void FluidSim3D::step(float dt) {
    diffuseVelocity(dt);

    int substeps = substepsNeeded(dt);
    lastSubsteps = substeps;
    float subDt = dt / substeps;
    for (int i = 0; i < substeps; ++i) {
        applyHeatSources(subDt);
        addBuoyancy(subDt);
        addVorticityConfinement(subDt);
        advectVelocity(subDt);
        project();

        // The flow carries the fluid and its heat (both at once).
        const Field3D* sources[2] = {&concentrationField, &temperatureField};
        Field3D* dests[2] = {&scalarTemp, &temperatureTemp};
        advectFields(sources, dests, 2, subDt);
        std::swap(concentrationField, scalarTemp);
        std::swap(temperatureField, temperatureTemp);
        setBoundary(concentrationField, Boundary3D::Concentration);
        setBoundary(temperatureField, Boundary3D::Temperature);
    }
}

// ---- Heaters, coolers and wall cooling ------------------------

void FluidSim3D::applyHeatSources(float dt) {
    float pull = std::min(1.0f, heaterStrength * dt);
    for (const HeatSource3D& s : heatSources) {
        float r = s.radius;
        int xMin = std::max(1, (int)(s.x - r)), xMax = std::min(gridW - 2, (int)(s.x + r) + 1);
        int yMin = std::max(1, (int)(s.y - r)), yMax = std::min(gridH - 2, (int)(s.y + r) + 1);
        int zMin = std::max(1, (int)(s.z - r)), zMax = std::min(gridD - 2, (int)(s.z + r) + 1);
        for (int z = zMin; z <= zMax; ++z)
            for (int y = yMin; y <= yMax; ++y)
                for (int x = xMin; x <= xMax; ++x) {
                    float d = std::sqrt((x - s.x) * (x - s.x) + (y - s.y) * (y - s.y) + (z - s.z) * (z - s.z));
                    if (d > r) continue;
                    float& T = temperatureField.at(x, y, z);
                    T += pull * (1.0f - d / r) * (s.temperature - T);
                }
    }

    float cooling = std::min(1.0f, wallCoolingRate * dt);
    float ambient = ambientTemperature;
    forEachInteriorCell([&](int x, int y, int z) {
        float& T = temperatureField.at(x, y, z);
        T += cooling * (ambient - T);
    });
}

// ---- Buoyancy (hydrostatic method, see fluid.cpp) --------------
//
// Same idea as 2D: add up the weight in every vertical COLUMN, then
// push sideways from heavy columns toward light ones. In 3D "sideways"
// means two directions, x and z, so a heavy column pushes out in all
// horizontal directions - like a drop of ink spreading on a table.

void FluidSim3D::addBuoyancy(float dt) {
    // (1) Upward push on every cell.
    forEachInteriorCell([&](int x, int y, int z) {
        float c = concentrationField.at(x, y, z);
        float T = temperatureField.at(x, y, z);
        float beta = expansionAir + c * (expansionFluid - expansionAir);
        buoyancy.at(x, y, z) = -gravity * atwood * c + gravity * beta * (T - ambientTemperature);
    });

    // (1b) Solid cells: use the nearest fluid cells at the SAME height
    //      (left/right and back/front), since pressure depends on depth.
    for (int index : solidCells) {
        int x = index % gridW;
        int y = (index / gridW) % gridH;
        int z = index / (gridW * gridH);
        float sum = 0.0f;
        int count = 0;
        const int dirs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        for (const auto& d : dirs) {
            int nx = x + d[0], nz = z + d[1];
            while (nx >= 1 && nx <= gridW - 2 && nz >= 1 && nz <= gridD - 2 && isSolid(nx, y, nz)) {
                nx += d[0];
                nz += d[1];
            }
            if (nx >= 1 && nx <= gridW - 2 && nz >= 1 && nz <= gridD - 2) {
                sum += buoyancy.at(nx, y, nz);
                count++;
            }
        }
        buoyancy.values[index] = (count > 0) ? sum / count : 0.0f;
    }

    // (2) Hydrostatic pressure: down each column from the top.
    //     Every column is independent, so the threads share them out.
    pool.parallelFor(gridD - 2, [&](int begin, int end) {
        for (int z = begin + 1; z < end + 1; ++z)
            for (int x = 1; x < gridW - 1; ++x) {
                hydrostatic.at(x, gridH - 2, z) = 0.0f;
                for (int y = gridH - 3; y >= 1; --y) {
                    float pushBetween = 0.5f * (buoyancy.at(x, y, z) + buoyancy.at(x, y + 1, z));
                    hydrostatic.at(x, y, z) = hydrostatic.at(x, y + 1, z) - pushBetween;
                }
            }
    });
    setBoundary(hydrostatic, Boundary3D::Scalar, false);

    // (3) Push sideways (x and z) from high hydrostatic pressure to low.
    forEachInteriorCell([&](int x, int y, int z) {
        velX.at(x, y, z) -= dt * 0.5f * (hydrostatic.at(x + 1, y, z) - hydrostatic.at(x - 1, y, z));
        velZ.at(x, y, z) -= dt * 0.5f * (hydrostatic.at(x, y, z + 1) - hydrostatic.at(x, y, z - 1));
    });
}

// ---- Vorticity confinement ------------------------------------
//
// In 2D the spin was a single number (clockwise or not). In 3D a swirl
// spins around an AXIS, so the curl is a vector pointing along it:
//   curl = (dVz/dy - dVy/dz,  dVx/dz - dVz/dx,  dVy/dx - dVx/dy)
// N points toward stronger spin; the push is strength * (N x curl).

void FluidSim3D::addVorticityConfinement(float dt) {
    if (!vorticityConfinement || vorticityStrength <= 0.0f) return;

    forEachInteriorCell([&](int x, int y, int z) {
        float dVz_dy = 0.5f * (velZ.at(x, y + 1, z) - velZ.at(x, y - 1, z));
        float dVy_dz = 0.5f * (velY.at(x, y, z + 1) - velY.at(x, y, z - 1));
        float dVx_dz = 0.5f * (velX.at(x, y, z + 1) - velX.at(x, y, z - 1));
        float dVz_dx = 0.5f * (velZ.at(x + 1, y, z) - velZ.at(x - 1, y, z));
        float dVy_dx = 0.5f * (velY.at(x + 1, y, z) - velY.at(x - 1, y, z));
        float dVx_dy = 0.5f * (velX.at(x, y + 1, z) - velX.at(x, y - 1, z));
        float cx = dVz_dy - dVy_dz, cy = dVx_dz - dVz_dx, cz = dVy_dx - dVx_dy;
        curlX.at(x, y, z) = cx;
        curlY.at(x, y, z) = cy;
        curlZ.at(x, y, z) = cz;
        curlLength.at(x, y, z) = std::sqrt(cx * cx + cy * cy + cz * cz);
    });

    float strength = vorticityStrength * dt;
    forEachInteriorCell([&](int x, int y, int z) {
        if (x < 2 || y < 2 || z < 2 || x > gridW - 3 || y > gridH - 3 || z > gridD - 3) return;
        if (!isFluid(x - 1, y, z) || !isFluid(x + 1, y, z) || !isFluid(x, y - 1, z) ||
            !isFluid(x, y + 1, z) || !isFluid(x, y, z - 1) || !isFluid(x, y, z + 1) ||
            isSolid(x, y, z)) return;
        float gx = 0.5f * (curlLength.at(x + 1, y, z) - curlLength.at(x - 1, y, z));
        float gy = 0.5f * (curlLength.at(x, y + 1, z) - curlLength.at(x, y - 1, z));
        float gz = 0.5f * (curlLength.at(x, y, z + 1) - curlLength.at(x, y, z - 1));
        float length = std::sqrt(gx * gx + gy * gy + gz * gz) + 1e-6f;
        float nx = gx / length, ny = gy / length, nz = gz / length;
        float wx = curlX.at(x, y, z), wy = curlY.at(x, y, z), wz = curlZ.at(x, y, z);
        // Cross product N x curl.
        velX.at(x, y, z) += strength * (ny * wz - nz * wy);
        velY.at(x, y, z) += strength * (nz * wx - nx * wz);
        velZ.at(x, y, z) += strength * (nx * wy - ny * wx);
    });
}

// ---- Advection (semi-Lagrangian, trilinear) --------------------
//
// Same idea as 2D: follow the velocity backward and read the old value
// there. Several fields are carried by the same flow, so we trace back
// once per cell and work out the 8 surrounding cells and their weights
// once, then read every field with them. (This is the slowest part of
// a 3D step, so it is worth doing once instead of 3 times.)

void FluidSim3D::advectFields(const Field3D* const* sources, Field3D* const* dests,
                              int count, float dt) {
    const float* u = velX.values.data();
    const float* v = velY.values.data();
    const float* w = velZ.values.data();
    const int sy = strideY, sz = strideZ;
    const float maxX = gridW - 1.5f, maxY = gridH - 1.5f, maxZ = gridD - 1.5f;

    forEachInteriorRow([&](int start, int y, int z) {
        for (int x = 1; x < gridW - 1; ++x) {
            int i = start + x - 1;
            if (solid[i]) continue;   // nothing moves inside an obstacle
            float px = std::clamp(x - dt * u[i], 0.5f, maxX);
            float py = std::clamp(y - dt * v[i], 0.5f, maxY);
            float pz = std::clamp(z - dt * w[i], 0.5f, maxZ);
            int x0 = (int)px, y0 = (int)py, z0 = (int)pz;
            float tx = px - x0, ty = py - y0, tz = pz - z0;
            int j = (z0 * gridH + y0) * gridW + x0;   // the corner cell
            // Weights of the 8 corners (they add up to 1).
            float w000 = (1 - tx) * (1 - ty) * (1 - tz), w100 = tx * (1 - ty) * (1 - tz);
            float w010 = (1 - tx) * ty * (1 - tz),       w110 = tx * ty * (1 - tz);
            float w001 = (1 - tx) * (1 - ty) * tz,       w101 = tx * (1 - ty) * tz;
            float w011 = (1 - tx) * ty * tz,             w111 = tx * ty * tz;
            for (int k = 0; k < count; ++k) {
                const float* f = sources[k]->values.data();
                dests[k]->values[i] =
                    w000 * f[j]           + w100 * f[j + 1] +
                    w010 * f[j + sy]      + w110 * f[j + sy + 1] +
                    w001 * f[j + sz]      + w101 * f[j + sz + 1] +
                    w011 * f[j + sy + sz] + w111 * f[j + sy + sz + 1];
            }
        }
    });
}

void FluidSim3D::advectVelocity(float dt) {
    // The velocity carries itself: trace with the OLD velocity, write
    // into the temp fields, then swap.
    const Field3D* sources[3] = {&velX, &velY, &velZ};
    Field3D* dests[3] = {&velXTemp, &velYTemp, &velZTemp};
    advectFields(sources, dests, 3, dt);
    std::swap(velX, velXTemp);
    std::swap(velY, velYTemp);
    std::swap(velZ, velZTemp);
    setBoundary(velX, Boundary3D::VelocityX);
    setBoundary(velY, Boundary3D::VelocityY);
    setBoundary(velZ, Boundary3D::VelocityZ);
}

// ---- Viscosity (implicit, Jacobi) ------------------------------
//   new = (old + a * sum of 6 neighbors) / (1 + 6a),   a = viscosity * dt

void FluidSim3D::diffuseVelocity(float dt) {
    float maxA = 0.0f;
    for (size_t i = 0; i < viscosityA.values.size(); ++i) {
        float c = concentrationField.values[i];
        viscosityA.values[i] = (viscosityAir + c * (viscosityFluid - viscosityAir)) * dt;
        maxA = std::max(maxA, viscosityA.values[i]);
    }
    lastViscosityIterations = 0;
    if (maxA <= 0.0f) return;

    // Each pass shrinks the error by about 6a / (1 + 6a); aim for 1%.
    float shrinkPerPass = 6.0f * maxA / (1.0f + 6.0f * maxA);
    int iterations = (int)std::ceil(std::log(0.01f) / std::log(shrinkPerPass));
    iterations = std::clamp(iterations, 1, maxViscosityIterations);
    lastViscosityIterations = iterations;

    diffuseComponent(velX, Boundary3D::VelocityX, iterations);
    diffuseComponent(velY, Boundary3D::VelocityY, iterations);
    diffuseComponent(velZ, Boundary3D::VelocityZ, iterations);
}

void FluidSim3D::diffuseComponent(Field3D& field, Boundary3D type, int iterations) {
    diffuseOld = field;
    const int n = gridW - 2, sy = strideY, sz = strideZ;
    for (int iter = 0; iter < iterations; ++iter) {
        const float* f = field.values.data();
        const float* old = diffuseOld.values.data();
        const float* A = viscosityA.values.data();
        float* out = diffuseNext.values.data();
        forEachInteriorRow([&](int start, int, int) {
            for (int i = start; i < start + n; ++i) {
                float neighbors = f[i - 1] + f[i + 1] + f[i - sy] + f[i + sy] + f[i - sz] + f[i + sz];
                out[i] = (old[i] + A[i] * neighbors) / (1.0f + 6.0f * A[i]);
            }
        });
        std::swap(field, diffuseNext);
        setBoundary(field, type);
    }
}

// ---- Pressure projection --------------------------------------
//   laplacian(p) = divergence  ->  p = (sum of 6 neighbors - divergence) / 6

void FluidSim3D::project() {
    const int n = gridW - 2, sy = strideY, sz = strideZ;
    {
        const float *u = velX.values.data(), *v = velY.values.data(), *w = velZ.values.data();
        float* div = divergence.values.data();
        forEachInteriorRow([&](int start, int, int) {
            for (int i = start; i < start + n; ++i) {
                div[i] = 0.5f * (u[i + 1] - u[i - 1] + v[i + sy] - v[i - sy] + w[i + sz] - w[i - sz]);
            }
        });
    }
    setBoundary(divergence, Boundary3D::Scalar);

    for (int iter = 0; iter < pressureIterations; ++iter) {
        const float* p = pressure.values.data();
        const float* div = divergence.values.data();
        float* out = pressureTemp.values.data();
        forEachInteriorRow([&](int start, int, int) {
            for (int i = start; i < start + n; ++i) {
                float neighbors = p[i - 1] + p[i + 1] + p[i - sy] + p[i + sy] + p[i - sz] + p[i + sz];
                out[i] = (neighbors - div[i]) * (1.0f / 6.0f);
            }
        });
        std::swap(pressure, pressureTemp);
        setBoundary(pressure, Boundary3D::Pressure);
    }

    {
        const float* p = pressure.values.data();
        float *u = velX.values.data(), *v = velY.values.data(), *w = velZ.values.data();
        forEachInteriorRow([&](int start, int, int) {
            for (int i = start; i < start + n; ++i) {
                u[i] -= 0.5f * (p[i + 1] - p[i - 1]);
                v[i] -= 0.5f * (p[i + sy] - p[i - sy]);
                w[i] -= 0.5f * (p[i + sz] - p[i - sz]);
            }
        });
    }
    setBoundary(velX, Boundary3D::VelocityX);
    setBoundary(velY, Boundary3D::VelocityY);
    setBoundary(velZ, Boundary3D::VelocityZ);
}

// ---- Walls -----------------------------------------------------
//
// Six walls now. For each wall, the velocity component pointing INTO
// it (x for the left/right walls, y for floor/ceiling, z for back/front)
// is mirrored; the two components ALONG it are mirrored (no-slip) or
// copied (free-slip); everything else is copied.
// Edges and corners are filled automatically: each pass below also
// covers the wall cells set by the passes before it.
//
// Wind tunnel: the left wall (x = 0) is the inlet, the right wall the
// outlet. The wind carries streaks of the fluid in the middle (z) plane,
// like the smoke "rake" in a real wind tunnel.

void FluidSim3D::setBoundary(Field3D& f, Boundary3D type, bool includeObstacles) {
    float along = noSlip ? -1.0f : 1.0f;
    auto sign = [&](Boundary3D into) {
        if (type == into) return -1.0f;
        bool isVelocity = (type == Boundary3D::VelocityX || type == Boundary3D::VelocityY ||
                           type == Boundary3D::VelocityZ);
        return isVelocity ? along : 1.0f;
    };

    // Left and right walls (x).
    float sx = sign(Boundary3D::VelocityX);
    for (int z = 1; z < gridD - 1; ++z)
        for (int y = 1; y < gridH - 1; ++y) {
            float& left = f.at(0, y, z);
            float& right = f.at(gridW - 1, y, z);
            float leftIn = f.at(1, y, z), rightIn = f.at(gridW - 2, y, z);
            if (windTunnel) {
                switch (type) {
                    case Boundary3D::VelocityX: left = windSpeed; break;
                    case Boundary3D::VelocityY:
                    case Boundary3D::VelocityZ: left = 0.0f; break;
                    case Boundary3D::Concentration: {
                        bool streak = streaksInWind && std::abs(z - gridD / 2) <= 1 && y % 6 < 2;
                        left = streak ? 1.0f : 0.0f;
                        break;
                    }
                    case Boundary3D::Temperature: left = ambientTemperature; break;
                    default: left = leftIn; break;
                }
                right = (type == Boundary3D::Pressure) ? -rightIn : rightIn;
            } else {
                left = sx * leftIn;
                right = sx * rightIn;
            }
        }
    // Floor and ceiling (y), including the x-wall cells.
    float sy = sign(Boundary3D::VelocityY);
    for (int z = 1; z < gridD - 1; ++z)
        for (int x = 0; x < gridW; ++x) {
            f.at(x, 0, z) = sy * f.at(x, 1, z);
            f.at(x, gridH - 1, z) = sy * f.at(x, gridH - 2, z);
        }
    // Back and front (z), every x and y.
    float sz = sign(Boundary3D::VelocityZ);
    for (int y = 0; y < gridH; ++y)
        for (int x = 0; x < gridW; ++x) {
            f.at(x, y, 0) = sz * f.at(x, y, 1);
            f.at(x, y, gridD - 1) = sz * f.at(x, y, gridD - 2);
        }

    if (includeObstacles) setObstacleBoundary(f, type);
}

void FluidSim3D::setObstacleBoundary(Field3D& f, Boundary3D type) {
    bool isVelocity = (type == Boundary3D::VelocityX || type == Boundary3D::VelocityY ||
                       type == Boundary3D::VelocityZ);
    float along = noSlip ? -1.0f : 1.0f;
    // For a neighbor along axis k (0 = x, 1 = y, 2 = z), the velocity
    // component k points into the surface.
    const Boundary3D intoAxis[3] = {Boundary3D::VelocityX, Boundary3D::VelocityY, Boundary3D::VelocityZ};
    const int offsets[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    for (int index : solidCells) {
        int x = index % gridW;
        int y = (index / gridW) % gridH;
        int z = index / (gridW * gridH);
        float sum = 0.0f;
        int count = 0;
        for (int axis = 0; axis < 3; ++axis) {
            float s = (type == intoAxis[axis]) ? -1.0f : (isVelocity ? along : 1.0f);
            for (int dir : {-1, 1}) {
                int nx = x + dir * offsets[axis][0];
                int ny = y + dir * offsets[axis][1];
                int nz = z + dir * offsets[axis][2];
                if (!isFluid(nx, ny, nz)) continue;
                sum += s * f.at(nx, ny, nz);
                count++;
            }
        }
        if (count > 0)       f.values[index] = sum / count;
        else if (isVelocity) f.values[index] = 0.0f;
    }
}

// ---- Stats -----------------------------------------------------

float FluidSim3D::averageTemperature() const {
    double sum = 0.0;
    long count = 0;
    for (int z = 1; z < gridD - 1; ++z)
        for (int y = 1; y < gridH - 1; ++y)
            for (int x = 1; x < gridW - 1; ++x)
                if (!isSolid(x, y, z)) { sum += temperatureField.at(x, y, z); count++; }
    return count > 0 ? (float)(sum / count) : ambientTemperature;
}

float FluidSim3D::maxTemperature() const {
    float m = ambientTemperature;
    for (int z = 1; z < gridD - 1; ++z)
        for (int y = 1; y < gridH - 1; ++y)
            for (int x = 1; x < gridW - 1; ++x)
                if (!isSolid(x, y, z)) m = std::max(m, temperatureField.at(x, y, z));
    return m;
}

float FluidSim3D::minTemperature() const {
    float m = ambientTemperature;
    for (int z = 1; z < gridD - 1; ++z)
        for (int y = 1; y < gridH - 1; ++y)
            for (int x = 1; x < gridW - 1; ++x)
                if (!isSolid(x, y, z)) m = std::min(m, temperatureField.at(x, y, z));
    return m;
}

float FluidSim3D::maxSpeed() const {
    float m2 = 0.0f;
    for (int z = 1; z < gridD - 1; ++z)
        for (int y = 1; y < gridH - 1; ++y)
            for (int x = 1; x < gridW - 1; ++x) {
                float vx = velX.at(x, y, z), vy = velY.at(x, y, z), vz = velZ.at(x, y, z);
                m2 = std::max(m2, vx * vx + vy * vy + vz * vz);
            }
    return std::sqrt(m2);
}
