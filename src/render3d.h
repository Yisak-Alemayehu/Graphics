// ---------------------------------------------------------------
// render3d.h - drawing the 3D simulation ("volume rendering").
//
// The 3D grid can't be shown as one flat picture. Instead, for every
// pixel we shoot a RAY from the eye through that pixel into the box,
// and walk along it in small steps ("ray marching"), reading the grid
// at each step (the GPU does this for all pixels at once, in
// shaders/volume.frag):
//   - smoke / steam / air: every step adds a little color and hides a
//     little of what is behind it, like looking into fog.
//   - liquids: where the ray first meets "more than half full" we draw
//     a shaded SURFACE (with light, shine and reflection); inside the
//     liquid the light is absorbed, so deep liquid looks darker.
//   - hot / cold places glow red / blue.
// Balls (heaters, coolers, obstacles) are drawn exactly as spheres.
//
// The grid is uploaded each frame as a 3D TEXTURE: a stack of images
// that the GPU can read at any (x, y, z), blending the 8 nearest cells.
// ---------------------------------------------------------------
#pragma once

#include "render.h"   // ViewArea, loadProgram, saveScreenshot

#include <vector>

// A tiny 3D vector, for the camera math.
struct Vec3 {
    float x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(Vec3 a, Vec3 b);
Vec3 cross(Vec3 a, Vec3 b);
Vec3 normalize(Vec3 v);

// An "orbit" camera: it always looks at 'target' from a point on a
// sphere around it. yaw = angle around the vertical axis, pitch = angle
// above the floor, distance = how far away.
// World units: the box goes from (0,0,0) to (1,1,1), y is up.
struct Camera3D {
    float yaw = 0.65f;       // radians
    float pitch = 0.38f;     // radians
    float distance = 2.5f;
    Vec3 target = {0.5f, 0.42f, 0.5f};
    float tanHalfFov = 0.36f;   // tan(half the vertical field of view): ~40 degrees

    Vec3 eye() const;
    // The camera's own directions: where it looks, its right, its up.
    void axes(Vec3& forward, Vec3& right, Vec3& up) const;
    // Direction of the ray through a point of the view square
    // (u, v from -1 to +1, v up).
    Vec3 rayDirection(float u, float v) const;
};

// A ball drawn exactly (heater, cooler or obstacle), in world units.
struct SceneBall {
    Vec3 center;
    float radius;
    float color[3];
    float glow;   // 0 = matte rock, 1 = glowing (heaters/coolers)
};

// Everything the volume shader needs besides the grid itself.
struct Scene3D {
    float fluidColor[3];
    bool isGas = false;
    float liquidOpacity = 8.0f;   // how fast light dies inside the liquid (per box width)
    float surfaceAlpha = 0.4f;    // how much the liquid surface hides what is behind it
    float roomTemperature = 20.0f;
    std::vector<SceneBall> balls;
    // Mouse preview: 0 = none, 1 = ring on the floor, 2 = ring around a point.
    int hoverMode = 0;
    Vec3 hoverPoint;
    float hoverRadius = 0.0f;
    float hoverColor[3] = {1, 1, 1};
};

class VolumeRenderer {
public:
    bool init(int gridW, int gridH, int gridD);
    // A different grid size (re-creates the 3D texture).
    void resizeGrid(int gridW, int gridH, int gridD);

    // Copy the simulation to the GPU: per cell, the fluid amount (0..1)
    // and the temperature.
    void upload(const std::vector<float>& concentration, const std::vector<float>& temperature);

    // Clear the window and draw the box into 'area'.
    void draw(int windowWidth, int windowHeight, const ViewArea& area,
              const Camera3D& camera, const Scene3D& scene);

    void shutdown();

    // Fraction of the view's resolution the rays are traced at. 0.5 =
    // a quarter of the pixels (4x faster), then smoothly scaled up.
    float renderScale = 0.5f;

private:
    void makeTarget(int size);

    int gridW = 0, gridH = 0, gridD = 0;
    unsigned int volumeProgram = 0, blitProgram = 0;
    unsigned int vao = 0, vbo = 0;
    unsigned int volumeTexture = 0;
    unsigned int targetFbo = 0, targetTexture = 0;   // the small image the rays go into
    int targetSize = 0;
    std::vector<unsigned short> packed;              // upload buffer
};

// Temperatures are stored in the texture as 0..1 over this range.
const float TEXTURE_TEMP_MIN = -20.0f;
const float TEXTURE_TEMP_RANGE = 140.0f;   // so -20 .. 120 C
