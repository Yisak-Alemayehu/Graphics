// ---------------------------------------------------------------
// views.cpp - view modes, color legend, velocity arrows and tracers.
// ---------------------------------------------------------------
#include "views.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

const char* viewModeName(ViewMode mode) {
    switch (mode) {
        case ViewMode::Normal:      return "Normal";
        case ViewMode::Speed:       return "Speed";
        case ViewMode::Temperature: return "Temperature";
        case ViewMode::Pressure:    return "Pressure";
        case ViewMode::Vorticity:   return "Vorticity";
    }
    return "";
}

// ---- Color maps -----------------------------------------------
//
// A color map turns a number t from 0 to 1 into a color. It is a list
// of "stops" (t, color); between two stops the colors are blended.

struct ColorStop {
    float t;
    float r, g, b;
};

// Speed: dark -> blue -> cyan -> yellow -> white ("more = brighter").
const ColorStop SPEED_MAP[] = {
    {0.00f, 0.03f, 0.03f, 0.08f},
    {0.25f, 0.10f, 0.22f, 0.70f},
    {0.50f, 0.10f, 0.70f, 0.85f},
    {0.75f, 0.98f, 0.85f, 0.20f},
    {1.00f, 1.00f, 1.00f, 1.00f},
};

// Temperature, fixed range 0..100 C: blue (cold), dark (room
// temperature, 20 C = t 0.2), red, orange, pale yellow (boiling).
const float TEMP_MIN = 0.0f, TEMP_MAX = 100.0f;
const ColorStop TEMPERATURE_MAP[] = {
    {0.00f, 0.15f, 0.45f, 1.00f},
    {0.20f, 0.08f, 0.08f, 0.11f},
    {0.50f, 0.85f, 0.15f, 0.10f},
    {0.80f, 1.00f, 0.60f, 0.10f},
    {1.00f, 1.00f, 1.00f, 0.70f},
};

// Pressure, low -> high: the "viridis" map (purple, blue, green, yellow).
// It is easy to read and still works for color-blind viewers.
const ColorStop PRESSURE_MAP[] = {
    {0.00f, 0.267f, 0.005f, 0.329f},
    {0.25f, 0.231f, 0.322f, 0.545f},
    {0.50f, 0.129f, 0.569f, 0.549f},
    {0.75f, 0.369f, 0.788f, 0.384f},
    {1.00f, 0.992f, 0.906f, 0.145f},
};

// Vorticity: blue = spinning clockwise, dark = not spinning,
// red = counter-clockwise. 0.5 is "no spin".
const ColorStop VORTICITY_MAP[] = {
    {0.00f, 0.30f, 0.65f, 1.00f},
    {0.50f, 0.05f, 0.05f, 0.07f},
    {1.00f, 1.00f, 0.35f, 0.20f},
};

const float SOLID_COLOR[3] = {0.42f, 0.44f, 0.48f};   // obstacles

template <int N>
static void colorFromMap(const ColorStop (&map)[N], float t, float out[3]) {
    t = std::clamp(t, 0.0f, 1.0f);
    int i = 0;
    while (i < N - 2 && t > map[i + 1].t) ++i;   // find the two stops around t
    float s = (t - map[i].t) / (map[i + 1].t - map[i].t);
    out[0] = map[i].r + s * (map[i + 1].r - map[i].r);
    out[1] = map[i].g + s * (map[i + 1].g - map[i].g);
    out[2] = map[i].b + s * (map[i + 1].b - map[i].b);
}

// ---- Making the colors ----------------------------------------

void FieldView::smoothRange(float& current, float target, bool reset) {
    if (reset)                 current = target;
    else if (target > current) current += 0.3f * (target - current);    // grow quickly
    else                       current += 0.02f * (target - current);   // shrink slowly
}

// The value at a percentile (0.99 = bigger than 99% of the values).
// Using this instead of the maximum ignores a few extreme cells (e.g.
// right next to a wall), so the rest of the picture keeps its contrast.
static float percentile(std::vector<float> list, float fraction) {
    if (list.empty()) return 0.0f;
    size_t k = (size_t)(fraction * (list.size() - 1));
    std::nth_element(list.begin(), list.begin() + k, list.end());
    return list[k];
}

// Speed squared at a cell, in (cells/s)^2.
static inline float speedSquared(const FluidSim& sim, int x, int y) {
    float u = sim.velocityX().at(x, y), v = sim.velocityY().at(x, y);
    return u * u + v * v;
}

void FieldView::makeColors(const FluidSim& sim, const FluidType& fluid, float subDt,
                           std::vector<float>& rgb) {
    gridW = sim.width();
    gridH = sim.height();
    const int count = gridW * gridH;
    values.assign(count, 0.0f);
    temperatures = sim.temperature().values;
    solid = sim.solidMask();

    bool reset = (mode != lastMode) || firstFrame;
    lastMode = mode;
    firstFrame = false;

    // The fastest speed in the box (m/s), in every mode: the arrows use it.
    {
        // (Compare squared speeds, so only one square root is needed.)
        const float h = cellSizeMeters(gridW);
        float topSquared = 0.0f;
        for (int y = 1; y < gridH - 1; ++y)
            for (int x = 1; x < gridW - 1; ++x)
                if (!solid[y * gridW + x])
                    topSquared = std::max(topSquared, speedSquared(sim, x, y));
        smoothRange(smoothSpeedMax, std::max(std::sqrt(topSquared) * h, 0.01f), reset);
    }

    if (mode == ViewMode::Normal) {
        values = sim.concentration().values;
        rangeMin = 0.0f;
        rangeMax = 1.0f;
        makeFluidColors(sim.concentration(), sim.temperature(), solid, fluid.color,
                        ROOM_TEMPERATURE, rgb);
        return;
    }

    // 1) Work out the shown quantity, in REAL units, for every inside cell.
    const Field2D& vx = sim.velocityX();
    const Field2D& vy = sim.velocityY();
    const float h = cellSizeMeters(gridW);   // metres per cell
    std::vector<float> forRange;             // values used to pick the color range
    forRange.reserve(count);

    for (int y = 1; y < gridH - 1; ++y) {
        for (int x = 1; x < gridW - 1; ++x) {
            int i = y * gridW + x;
            if (solid[i]) continue;
            float v = 0.0f;
            switch (mode) {
                case ViewMode::Speed:
                    // cells/s -> m/s
                    v = std::sqrt(speedSquared(sim, x, y)) * h;
                    break;
                case ViewMode::Temperature:
                    v = sim.temperature().at(x, y);
                    break;
                case ViewMode::Pressure: {
                    // The simulation stores pressure / density. Two parts:
                    //   hydrostatic (cells^2/s^2) + projection / subDt.
                    // Times cellSize^2 gives m^2/s^2; times a density gives Pa.
                    // We use the heavier fluid's density, so a pool shows the
                    // textbook value p = density * g * depth.
                    float perDensity = sim.hydrostaticPressure().at(x, y)
                                     + sim.projectionPressure().at(x, y) / subDt;
                    float density = std::max(fluid.density, AIR_DENSITY);
                    v = density * perDensity * h * h;
                    forRange.push_back(v);
                    break;
                }
                case ViewMode::Vorticity:
                    // curl = d(vy)/dx - d(vx)/dy. Units: (cells/s) per cell = 1/s,
                    // which is the same in real units.
                    v = 0.5f * ((vy.at(x + 1, y) - vy.at(x - 1, y))
                              - (vx.at(x, y + 1) - vx.at(x, y - 1)));
                    forRange.push_back(std::fabs(v));
                    break;
                default:
                    break;
            }
            values[i] = v;
        }
    }

    // 2) Choose the color range (smoothed, so it does not flicker).
    switch (mode) {
        case ViewMode::Speed:
            rangeMin = 0.0f;
            rangeMax = smoothSpeedMax;   // worked out above
            break;
        case ViewMode::Temperature:
            rangeMin = TEMP_MIN;
            rangeMax = TEMP_MAX;
            break;
        case ViewMode::Pressure: {
            // Only DIFFERENCES in pressure push the fluid, so we show the
            // pressure relative to the lowest value in the box.
            float low = forRange.empty() ? 0.0f : *std::min_element(forRange.begin(), forRange.end());
            float high = forRange.empty() ? 0.0f : *std::max_element(forRange.begin(), forRange.end());
            for (float& v : values) v -= low;
            float minimumSpan = std::max(fluid.density, AIR_DENSITY) * GRAVITY_REAL * 0.001f;
            smoothRange(smoothPressureSpan, std::max(high - low, minimumSpan), reset);
            rangeMin = 0.0f;
            rangeMax = smoothPressureSpan;
            break;
        }
        case ViewMode::Vorticity:
            smoothRange(smoothVorticity, std::max(percentile(forRange, 0.99f), 0.5f), reset);
            rangeMin = -smoothVorticity;
            rangeMax = smoothVorticity;
            break;
        default:
            break;
    }

    // 3) Value -> color.
    for (int y = 0; y < gridH; ++y) {
        for (int x = 0; x < gridW; ++x) {
            int i = y * gridW + x;
            float* out = &rgb[3 * i];
            if (solid[i]) {
                for (int k = 0; k < 3; ++k) out[k] = SOLID_COLOR[k];
                continue;
            }
            // The wall ring shows the cell just inside it.
            int insideX = std::clamp(x, 1, gridW - 2), insideY = std::clamp(y, 1, gridH - 2);
            float v = (mode == ViewMode::Temperature) ? sim.temperature().at(x, y)
                                                      : values[insideY * gridW + insideX];
            float t = (v - rangeMin) / (rangeMax - rangeMin);
            switch (mode) {
                case ViewMode::Speed:       colorFromMap(SPEED_MAP, t, out); break;
                case ViewMode::Temperature: colorFromMap(TEMPERATURE_MAP, t, out); break;
                case ViewMode::Pressure:    colorFromMap(PRESSURE_MAP, t, out); break;
                case ViewMode::Vorticity:   colorFromMap(VORTICITY_MAP, t, out); break;
                default: break;
            }
        }
    }
}

// ---- The legend -----------------------------------------------

// A number with about 3 significant digits ("0.0123", "1.23", "123").
static std::string shortNumber(float v) {
    float a = std::fabs(v);
    const char* format = (a >= 100) ? "%.0f" : (a >= 10) ? "%.1f" : (a >= 1) ? "%.2f" : "%.3f";
    char buf[32];
    std::snprintf(buf, sizeof(buf), format, v);
    return buf;
}

// Pressure in Pa, or kPa when it is big.
static std::string pressureText(float pa) {
    if (std::fabs(pa) >= 1000.0f) return shortNumber(pa / 1000.0f) + " kPa";
    return shortNumber(pa) + " Pa";
}

void FieldView::drawLegend(UI& ui, float x, float y, float w, const FluidType& fluid,
                           int mouseCellX, int mouseCellY) const {
    ui.rect(x, y, w, LEGEND_H, {Theme::card.r, Theme::card.g, Theme::card.b, 0.92f});
    const float pad = 10;
    float barX = x + pad, barW = w - 2 * pad;
    float titleY = y + 6, barY = y + 27, labelY = y + 43;
    const float barH = 11;

    // Title (what is shown) on the left.
    std::string title;
    switch (mode) {
        case ViewMode::Normal:      title = "NORMAL"; break;
        case ViewMode::Speed:       title = "SPEED m/s"; break;
        case ViewMode::Temperature: title = "TEMPERATURE C"; break;
        case ViewMode::Pressure:    title = "PRESSURE"; break;
        case ViewMode::Vorticity:   title = "VORTICITY 1/s"; break;
    }
    ui.text(barX, titleY, title, 2, Theme::heading);

    // The value under the mouse, on the right.
    bool mouseInside = mouseCellX >= 0 && mouseCellX < gridW && mouseCellY >= 0 && mouseCellY < gridH;
    if (mouseInside && !values.empty()) {
        int i = mouseCellY * gridW + mouseCellX;
        std::string here;
        if (solid[i]) {
            here = "solid";
        } else {
            float v = values[i];
            switch (mode) {
                case ViewMode::Normal: {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "%s %.0f%%  %.0f C", fluid.name,
                                  100.0f * std::clamp(v, 0.0f, 1.0f), temperatures[i]);
                    here = buf;
                    break;
                }
                case ViewMode::Speed:       here = shortNumber(v) + " m/s"; break;
                case ViewMode::Temperature: here = shortNumber(temperatures[i]) + " C"; break;
                case ViewMode::Pressure:    here = pressureText(v); break;
                case ViewMode::Vorticity:   here = shortNumber(v) + " 1/s"; break;
            }
        }
        here = "mouse: " + here;
        ui.text(x + w - pad - UI::textWidth(here, 2), titleY, here, 2, Theme::text);
    }

    // The color bar, made of thin slices.
    const int slices = 96;
    for (int s = 0; s < slices; ++s) {
        float t = (s + 0.5f) / slices;
        float c[3];
        switch (mode) {
            case ViewMode::Normal: {
                const float air[3] = {0.035f, 0.04f, 0.055f};
                for (int k = 0; k < 3; ++k) c[k] = air[k] + t * (0.85f * fluid.color[k] - air[k]);
                break;
            }
            case ViewMode::Speed:       colorFromMap(SPEED_MAP, t, c); break;
            case ViewMode::Temperature: colorFromMap(TEMPERATURE_MAP, t, c); break;
            case ViewMode::Pressure:    colorFromMap(PRESSURE_MAP, t, c); break;
            case ViewMode::Vorticity:   colorFromMap(VORTICITY_MAP, t, c); break;
        }
        ui.rect(barX + barW * s / slices, barY, barW / slices + 1, barH, {c[0], c[1], c[2], 1.0f});
    }

    // Labels under the bar: a left one, a right one, and some in between.
    auto label = [&](float t, const std::string& text) {
        float tw = UI::textWidth(text, 2);
        float lx = std::clamp(barX + t * barW - tw / 2, barX, barX + barW - tw);
        ui.text(lx, labelY, text, 2, Theme::textDim);
    };
    switch (mode) {
        case ViewMode::Normal:
            label(0.0f, "air");
            label(1.0f, fluid.name);
            label(0.5f, "red = hot, blue = cold");
            break;
        case ViewMode::Speed:
            label(0.0f, "0");
            label(0.5f, shortNumber(rangeMax / 2));
            label(1.0f, shortNumber(rangeMax));
            break;
        case ViewMode::Temperature:
            label(0.0f, "0");
            label(0.2f, "20");
            label(0.5f, "50");
            label(0.8f, "80");
            label(1.0f, "100");
            break;
        case ViewMode::Pressure:
            label(0.0f, "0 (lowest)");
            label(1.0f, "+" + pressureText(rangeMax));
            break;
        case ViewMode::Vorticity:
            label(0.0f, shortNumber(rangeMin) + " clockwise");
            label(0.5f, "0");
            label(1.0f, "counter +" + shortNumber(rangeMax));
            break;
    }
}

// ---- Velocity arrows ------------------------------------------

void drawVelocityArrows(UI& ui, const ViewArea& area, const FluidSim& sim, float speedScale) {
    const int spacing = 12;   // cells between arrows
    const int W = sim.width(), H = sim.height();
    const float h = cellSizeMeters(W);
    const float cellPixels = (float)area.size / W;
    const float maxLength = spacing * cellPixels * 0.9f;   // a full arrow almost touches the next
    const Color color = {1.0f, 1.0f, 1.0f, 0.8f};

    for (int gy = spacing / 2; gy < H - 1; gy += spacing) {
        for (int gx = spacing / 2; gx < W - 1; gx += spacing) {
            if (sim.isSolid(gx, gy)) continue;
            float vx = sim.velocityX().at(gx, gy), vy = sim.velocityY().at(gx, gy);
            float speed = std::hypot(vx, vy) * h;              // m/s
            float fraction = std::min(1.0f, speed / speedScale);
            if (fraction < 0.05f) continue;                     // too slow to draw

            float length = fraction * maxLength;
            // Direction on screen (screen y points down, so flip vy).
            float dx = vx / std::hypot(vx, vy), dy = -vy / std::hypot(vx, vy);
            float cx = area.x + (gx + 0.5f) * cellPixels;
            float cy = area.y + (H - gy - 0.5f) * cellPixels;
            float x0 = cx - dx * length / 2, y0 = cy - dy * length / 2;
            float x1 = cx + dx * length / 2, y1 = cy + dy * length / 2;
            ui.line(x0, y0, x1, y1, 1.5f, color);

            // Arrow head: two short lines going back from the tip at +-30 degrees.
            float head = std::max(3.0f, 0.35f * length);
            const float c30 = 0.866f, s30 = 0.5f;
            float bx = -dx, by = -dy;   // pointing back along the arrow
            ui.line(x1, y1, x1 + head * (bx * c30 - by * s30), y1 + head * (bx * s30 + by * c30), 1.5f, color);
            ui.line(x1, y1, x1 + head * (bx * c30 + by * s30), y1 + head * (-bx * s30 + by * c30), 1.5f, color);
        }
    }
}

// ---- Tracers --------------------------------------------------

float Tracers::random01() {
    // A tiny random number generator ("xorshift"): fast and good enough.
    randomState ^= randomState << 13;
    randomState ^= randomState >> 17;
    randomState ^= randomState << 5;
    return (randomState & 0xFFFFFF) / (float)0x1000000;
}

void Tracers::init(int count, int w, int h) {
    gridW = w;
    gridH = h;
    particles.resize(count);
    for (Particle& p : particles) {
        p.x = 1.0f + random01() * (gridW - 3);
        p.y = 1.0f + random01() * (gridH - 3);
        p.life = 3.0f + random01() * 4.0f;
        p.age = random01() * p.life;   // different ages, so they are not all reborn at once
    }
}

void Tracers::respawn(Particle& p) {
    p.x = 1.0f + random01() * (gridW - 3);
    p.y = 1.0f + random01() * (gridH - 3);
    p.age = 0.0f;
    p.life = 3.0f + random01() * 4.0f;
}

void Tracers::update(const FluidSim& sim, float dt) {
    const Field2D& vx = sim.velocityX();
    const Field2D& vy = sim.velocityY();
    for (Particle& p : particles) {
        // "Midpoint" step: look at the velocity half a step ahead. This
        // follows curved paths much better than one straight step.
        float midX = p.x + 0.5f * dt * vx.sample(p.x, p.y);
        float midY = p.y + 0.5f * dt * vy.sample(p.x, p.y);
        p.x += dt * vx.sample(midX, midY);
        p.y += dt * vy.sample(midX, midY);
        p.age += dt;

        bool outside = p.x < 1 || p.x > gridW - 2 || p.y < 1 || p.y > gridH - 2;
        if (outside || p.age > p.life || sim.isSolid((int)(p.x + 0.5f), (int)(p.y + 0.5f))) {
            respawn(p);
        }
    }
}

void Tracers::draw(UI& ui, const ViewArea& area) const {
    const float cellPixels = (float)area.size / gridW;
    for (const Particle& p : particles) {
        // Fade in when born and out before being reborn (no popping).
        float alpha = std::min({1.0f, p.age / 0.3f, (p.life - p.age) / 0.5f});
        if (alpha <= 0.0f) continue;
        float sx = area.x + (p.x + 0.5f) * cellPixels;
        float sy = area.y + (gridH - p.y - 0.5f) * cellPixels;
        ui.rect(sx - 1, sy - 1, 2, 2, {1.0f, 1.0f, 1.0f, 0.85f * alpha});
    }
}
