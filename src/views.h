// ---------------------------------------------------------------
// views.h - different ways of LOOKING at the same flow (milestone 6).
//
// The simulation always computes the same things (velocity, pressure,
// temperature, ...). A "view mode" only chooses which of them is turned
// into colors:
//   Normal      - the fluid in its own color, with a hot/cold glow
//   Speed       - how fast it moves (m/s)
//   Temperature - degrees C
//   Pressure    - Pa (high where fluid is pushed together / deep down)
//   Vorticity   - how fast it spins (1/s), red = counter-clockwise
// On top of any mode you can switch on:
//   Arrows      - a grid of arrows showing the velocity
//   Tracers     - thousands of tiny particles carried by the flow
// ---------------------------------------------------------------
#pragma once

#include "fluid.h"
#include "fluids.h"
#include "render.h"   // ViewArea
#include "ui.h"

#include <string>
#include <vector>

enum class ViewMode { Normal, Speed, Temperature, Pressure, Vorticity };
const int VIEW_MODE_COUNT = 5;

const char* viewModeName(ViewMode mode);

// Height of the color legend drawn under (or over) the fluid view.
const float LEGEND_H = 62;
const float LEGEND_GAP = 8;   // space between the view and the legend below it

// Turns the simulation into colors for the selected view mode and
// remembers the numbers it showed (for the legend and the mouse readout).
class FieldView {
public:
    ViewMode mode = ViewMode::Normal;

    // Fill rgb (3 floats per cell) for the current mode.
    // subDt = length of one simulation sub-step (needed for pressure).
    void makeColors(const FluidSim& sim, const FluidType& fluid, float subDt,
                    std::vector<float>& rgb);

    // The legend: a color bar with the range in real units, plus the
    // value under the mouse (mouseCellX/Y < 0 = mouse not in the fluid).
    void drawLegend(UI& ui, float x, float y, float w, const FluidType& fluid,
                    int mouseCellX, int mouseCellY) const;

    // Largest speed currently on screen (m/s), smoothed. The arrows use
    // it so they stay readable for slow AND fast flows.
    float speedScale() const { return smoothSpeedMax; }

private:
    // Update the smoothed color range: grow at once, shrink slowly, so
    // the colors do not flicker from frame to frame.
    static void smoothRange(float& current, float target, bool reset);

    std::vector<float> values;         // the shown quantity per cell, real units
    std::vector<float> temperatures;   // copy of the temperatures (mouse readout)
    int gridW = 0, gridH = 0;
    std::vector<unsigned char> solid;

    float rangeMin = 0, rangeMax = 1;   // the legend's range for this frame
    float smoothSpeedMax = 0.05f;       // m/s
    float smoothVorticity = 1.0f;       // 1/s
    float smoothPressureSpan = 1.0f;    // Pa
    ViewMode lastMode = ViewMode::Normal;
    bool firstFrame = true;
};

// Arrows showing the velocity on a coarse grid. speedScale (m/s) is
// drawn as a full-length arrow.
void drawVelocityArrows(UI& ui, const ViewArea& area, const FluidSim& sim, float speedScale);

// Massless particles that just follow the flow, like dust in the air.
class Tracers {
public:
    void init(int count, int gridW, int gridH);
    // Move every particle with the local velocity for dt seconds.
    void update(const FluidSim& sim, float dt);
    void draw(UI& ui, const ViewArea& area) const;

private:
    struct Particle {
        float x, y;     // position in cells (cell centers are whole numbers)
        float age;      // seconds since it was (re)born
        float life;     // seconds it lives before it is reborn somewhere else
    };
    void respawn(Particle& p);
    float random01();

    std::vector<Particle> particles;
    int gridW = 0, gridH = 0;
    unsigned int randomState = 12345;
};
