// ---------------------------------------------------------------
// render3d.cpp - OpenGL side of the 3D view.
//
// Each frame:
//   1. upload the grid to a 3D texture (2 numbers per cell),
//   2. trace the rays into a SMALL off-screen image (renderScale of the
//      view size) - ray marching is the expensive part, so fewer pixels
//      keep it fast on this laptop's GPU,
//   3. draw that image, smoothly enlarged, into the view square.
// ---------------------------------------------------------------
#include "render3d.h"
#include "ui.h"   // Theme colors

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

// ---- Vector helpers -------------------------------------------

float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 normalize(Vec3 v) {
    float length = std::sqrt(dot(v, v));
    return length > 0 ? v * (1.0f / length) : v;
}

// ---- Camera ----------------------------------------------------

Vec3 Camera3D::eye() const {
    // A point on a sphere around the target (spherical coordinates).
    Vec3 offset = {std::cos(pitch) * std::sin(yaw),
                   std::sin(pitch),
                   std::cos(pitch) * std::cos(yaw)};
    return target + offset * distance;
}

void Camera3D::axes(Vec3& forward, Vec3& right, Vec3& up) const {
    forward = normalize(target - eye());
    right = normalize(cross(forward, {0, 1, 0}));   // horizontal, to the right
    up = cross(right, forward);                      // completes the set
}

Vec3 Camera3D::rayDirection(float u, float v) const {
    Vec3 forward, right, up;
    axes(forward, right, up);
    return normalize(forward + right * (u * tanHalfFov) + up * (v * tanHalfFov));
}

// ---- VolumeRenderer --------------------------------------------

bool VolumeRenderer::init(int w, int h, int d) {
    volumeProgram = loadProgram("grid.vert", "volume.frag");
    blitProgram = loadProgram("grid.vert", "blit.frag");
    if (!volumeProgram || !blitProgram) return false;

    // One rectangle covering the target (same as the 2D renderer).
    const float corners[] = {
        -1.0f, -1.0f, 0.0f, 0.0f,    1.0f, -1.0f, 1.0f, 0.0f,    1.0f, 1.0f, 1.0f, 1.0f,
        -1.0f, -1.0f, 0.0f, 0.0f,    1.0f,  1.0f, 1.0f, 1.0f,   -1.0f, 1.0f, 0.0f, 1.0f,
    };
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(corners), corners, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    resizeGrid(w, h, d);
    return true;
}

void VolumeRenderer::resizeGrid(int w, int h, int d) {
    gridW = w;
    gridH = h;
    gridD = d;
    if (volumeTexture) glDeleteTextures(1, &volumeTexture);
    glGenTextures(1, &volumeTexture);
    glBindTexture(GL_TEXTURE_3D, volumeTexture);
    // GL_LINEAR on a 3D texture = blend the 8 nearest cells (trilinear),
    // so the box looks smooth instead of made of little cubes.
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    // 2 channels per cell (fluid amount, temperature), 16 bits each:
    // half the size of floats, and still 65536 steps of precision.
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RG16, w, h, d, 0, GL_RG, GL_UNSIGNED_SHORT, nullptr);
    packed.assign((size_t)w * h * d * 2, 0);
}

void VolumeRenderer::upload(const std::vector<float>& concentration,
                            const std::vector<float>& temperature) {
    // Pack each value into 0..65535.
    for (size_t i = 0; i < concentration.size(); ++i) {
        float c = std::clamp(concentration[i], 0.0f, 1.0f);
        float t = std::clamp((temperature[i] - TEXTURE_TEMP_MIN) / TEXTURE_TEMP_RANGE, 0.0f, 1.0f);
        packed[2 * i]     = (unsigned short)(c * 65535.0f + 0.5f);
        packed[2 * i + 1] = (unsigned short)(t * 65535.0f + 0.5f);
    }
    glBindTexture(GL_TEXTURE_3D, volumeTexture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 0, gridW, gridH, gridD,
                    GL_RG, GL_UNSIGNED_SHORT, packed.data());
}

void VolumeRenderer::makeTarget(int size) {
    if (size == targetSize) return;
    targetSize = size;
    if (targetTexture) glDeleteTextures(1, &targetTexture);
    if (targetFbo) glDeleteFramebuffers(1, &targetFbo);

    // An off-screen image to draw into (a "framebuffer object").
    glGenTextures(1, &targetTexture);
    glBindTexture(GL_TEXTURE_2D, targetTexture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, size, size, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);

    glGenFramebuffers(1, &targetFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, targetTexture, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::fprintf(stderr, "Off-screen framebuffer is incomplete\n");
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void VolumeRenderer::draw(int windowWidth, int windowHeight, const ViewArea& area,
                          const Camera3D& camera, const Scene3D& scene) {
    // Clear the whole window.
    glViewport(0, 0, windowWidth, windowHeight);
    glClearColor(Theme::background.r, Theme::background.g, Theme::background.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    // ---- 1) Trace the rays into the small image ----
    makeTarget(std::max(64, (int)(area.size * renderScale)));
    glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
    glViewport(0, 0, targetSize, targetSize);

    GLuint p = volumeProgram;
    glUseProgram(p);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_3D, volumeTexture);
    glUniform1i(glGetUniformLocation(p, "volume"), 0);

    Vec3 eye = camera.eye(), forward, right, up;
    camera.axes(forward, right, up);
    glUniform3f(glGetUniformLocation(p, "eye"), eye.x, eye.y, eye.z);
    glUniform3f(glGetUniformLocation(p, "camForward"), forward.x, forward.y, forward.z);
    glUniform3f(glGetUniformLocation(p, "camRight"), right.x, right.y, right.z);
    glUniform3f(glGetUniformLocation(p, "camUp"), up.x, up.y, up.z);
    glUniform1f(glGetUniformLocation(p, "tanHalfFov"), camera.tanHalfFov);
    glUniform1f(glGetUniformLocation(p, "pixelAngle"), 2.0f * camera.tanHalfFov / targetSize);

    // World (0..1 over the inside of the box) -> texture coordinates.
    // The outer ring of cells is the wall, so the inside covers cells
    // 1 .. N-2: texture = (1 + world * (N - 2)) / N.
    glUniform3f(glGetUniformLocation(p, "texScale"),
                (gridW - 2.0f) / gridW, (gridH - 2.0f) / gridH, (gridD - 2.0f) / gridD);
    glUniform3f(glGetUniformLocation(p, "texOffset"), 1.0f / gridW, 1.0f / gridH, 1.0f / gridD);
    // Step along the ray: a bit less than one cell, so no cell is skipped.
    float cell = 1.0f / (gridW - 2);
    glUniform1f(glGetUniformLocation(p, "stepSize"), 0.75f * cell);
    glUniform1f(glGetUniformLocation(p, "cellSize"), cell);
    glUniform1i(glGetUniformLocation(p, "maxSteps"), (int)(1.8f / (0.75f * cell)) + 2);

    glUniform3fv(glGetUniformLocation(p, "fluidColor"), 1, scene.fluidColor);
    glUniform1i(glGetUniformLocation(p, "isGas"), scene.isGas ? 1 : 0);
    glUniform1f(glGetUniformLocation(p, "liquidOpacity"), scene.liquidOpacity);
    glUniform1f(glGetUniformLocation(p, "surfaceAlpha"), scene.surfaceAlpha);
    glUniform1f(glGetUniformLocation(p, "roomTemperature"), scene.roomTemperature);
    glUniform1f(glGetUniformLocation(p, "tempMin"), TEXTURE_TEMP_MIN);
    glUniform1f(glGetUniformLocation(p, "tempRange"), TEXTURE_TEMP_RANGE);

    // Balls: center + radius, and color + glow.
    const int MAX_BALLS = 16;
    int ballCount = std::min((int)scene.balls.size(), MAX_BALLS);
    std::vector<float> ballShape(4 * MAX_BALLS, 0.0f), ballColor(4 * MAX_BALLS, 0.0f);
    for (int i = 0; i < ballCount; ++i) {
        const SceneBall& b = scene.balls[i];
        ballShape[4 * i + 0] = b.center.x;
        ballShape[4 * i + 1] = b.center.y;
        ballShape[4 * i + 2] = b.center.z;
        ballShape[4 * i + 3] = b.radius;
        for (int k = 0; k < 3; ++k) ballColor[4 * i + k] = b.color[k];
        ballColor[4 * i + 3] = b.glow;
    }
    glUniform1i(glGetUniformLocation(p, "ballCount"), ballCount);
    glUniform4fv(glGetUniformLocation(p, "balls"), MAX_BALLS, ballShape.data());
    glUniform4fv(glGetUniformLocation(p, "ballColors"), MAX_BALLS, ballColor.data());

    glUniform1i(glGetUniformLocation(p, "hoverMode"), scene.hoverMode);
    glUniform3f(glGetUniformLocation(p, "hoverPoint"), scene.hoverPoint.x, scene.hoverPoint.y, scene.hoverPoint.z);
    glUniform1f(glGetUniformLocation(p, "hoverRadius"), scene.hoverRadius);
    glUniform3fv(glGetUniformLocation(p, "hoverColor"), 1, scene.hoverColor);

    glBindVertexArray(vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);

    // ---- 2) Show the small image, enlarged, in the view square ----
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    int bottomY = windowHeight - area.y - area.size;   // OpenGL measures y from the bottom
    glViewport(area.x, bottomY, area.size, area.size);
    glUseProgram(blitProgram);
    glBindTexture(GL_TEXTURE_2D, targetTexture);
    glUniform1i(glGetUniformLocation(blitProgram, "image"), 0);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

void VolumeRenderer::shutdown() {
    glDeleteTextures(1, &volumeTexture);
    glDeleteTextures(1, &targetTexture);
    glDeleteFramebuffers(1, &targetFbo);
    glDeleteBuffers(1, &vbo);
    glDeleteVertexArrays(1, &vao);
    glDeleteProgram(volumeProgram);
    glDeleteProgram(blitProgram);
}
