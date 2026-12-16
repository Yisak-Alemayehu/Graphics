// ---------------------------------------------------------------
// render.cpp - OpenGL drawing code.
// ---------------------------------------------------------------
#include "render.h"
#include "ui.h"        // Theme colors

#include <glad/gl.h>   // OpenGL function declarations (loaded in main.cpp)

// stb_image_write: a small public-domain library (comes with GLFW in
// deps/) that writes PNG files. The IMPLEMENTATION define puts its code
// in this file; it must appear in exactly one .cpp file.
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

std::string readTextFile(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        std::fprintf(stderr, "Could not open file: %s\n", path.c_str());
        return "";
    }
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

void makeFluidColors(const Field2D& concentration, const Field2D& temperature,
                     const std::vector<unsigned char>& solid,
                     const float fluidColor[3], float roomTemperature,
                     std::vector<float>& rgb) {
    const float air[3]  = {0.035f, 0.04f, 0.055f};   // background air: almost black
    const float hot[3]  = {1.00f, 0.30f, 0.05f};     // glow for hot
    const float cold[3] = {0.20f, 0.65f, 1.00f};     // glow for cold
    const float rock[3] = {0.42f, 0.44f, 0.48f};     // obstacles

    for (int i = 0; i < concentration.width * concentration.height; ++i) {
        if (solid[i]) {
            for (int k = 0; k < 3; ++k) rgb[3 * i + k] = rock[k];
            continue;
        }
        // 1) Mix air color and fluid color by how much fluid is in the cell.
        float c = std::clamp(concentration.values[i], 0.0f, 1.0f);
        float color[3];
        for (int k = 0; k < 3; ++k) color[k] = air[k] + c * (0.85f * fluidColor[k] - air[k]);

        // 2) Temperature glow. 0 at room temperature, full at +70 C / -15 C.
        float T = temperature.values[i];
        float hotness  = std::clamp((T - roomTemperature) / 70.0f, 0.0f, 1.0f);
        float coldness = std::clamp((roomTemperature - T) / 15.0f, 0.0f, 1.0f);
        for (int k = 0; k < 3; ++k) {
            color[k] += 0.7f * hotness  * (hot[k]  - color[k]);
            color[k] += 0.7f * coldness * (cold[k] - color[k]);
            rgb[3 * i + k] = color[k];
        }
    }
}

bool saveScreenshot(const std::string& path, int width, int height) {
    // Read the pixels of the frame we just drew (3 bytes per pixel: r, g, b).
    std::vector<unsigned char> pixels(width * height * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());

    // OpenGL's rows start at the BOTTOM, image files start at the TOP.
    stbi_flip_vertically_on_write(1);
    bool ok = stbi_write_png(path.c_str(), width, height, 3, pixels.data(), width * 3) != 0;
    if (ok) std::printf("Saved screenshot: %s\n", path.c_str());
    else    std::fprintf(stderr, "Could not save screenshot: %s\n", path.c_str());
    return ok;
}

// Compile one shader stage (vertex or fragment) from source text.
// Returns 0 on failure and prints the compiler's error message.
static GLuint compileShader(GLenum type, const std::string& source, const char* name) {
    GLuint shader = glCreateShader(type);
    const char* src = source.c_str();
    glShaderSource(shader, 1, &src, nullptr);
    glCompileShader(shader);

    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        std::fprintf(stderr, "Shader compile error in %s:\n%s\n", name, log);
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

// Load a vertex + fragment shader from the shaders/ folder and link
// them into one "program" the GPU can run.
unsigned int loadProgram(const char* vertFile, const char* fragFile) {
    std::string vertSrc = readTextFile(std::string(SHADER_DIR) + vertFile);
    std::string fragSrc = readTextFile(std::string(SHADER_DIR) + fragFile);
    if (vertSrc.empty() || fragSrc.empty()) return 0;

    GLuint vs = compileShader(GL_VERTEX_SHADER, vertSrc, vertFile);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fragSrc, fragFile);
    if (!vs || !fs) return 0;

    GLuint program = glCreateProgram();
    glAttachShader(program, vs);
    glAttachShader(program, fs);
    glLinkProgram(program);

    // Once linked, the separate stages are no longer needed.
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetProgramInfoLog(program, sizeof(log), nullptr, log);
        std::fprintf(stderr, "Shader link error:\n%s\n", log);
        glDeleteProgram(program);
        return 0;
    }
    return program;
}

bool Renderer::init(int gridWidth, int gridHeight) {
    gridW = gridWidth;
    gridH = gridHeight;

    // 1) Shader program: tells the GPU how to place and color pixels.
    shaderProgram = loadProgram("grid.vert", "grid.frag");
    if (!shaderProgram) return false;

    // 2) A rectangle covering the whole window, made of two triangles.
    //    OpenGL's screen coordinates go from -1 (left/bottom) to +1 (right/top).
    //    Each corner: x, y position, then u, v texture coordinate (0..1).
    const float corners[] = {
        //  x      y     u     v
        -1.0f, -1.0f, 0.0f, 0.0f,   // bottom-left
         1.0f, -1.0f, 1.0f, 0.0f,   // bottom-right
         1.0f,  1.0f, 1.0f, 1.0f,   // top-right

        -1.0f, -1.0f, 0.0f, 0.0f,   // bottom-left
         1.0f,  1.0f, 1.0f, 1.0f,   // top-right
        -1.0f,  1.0f, 0.0f, 1.0f,   // top-left
    };

    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(corners), corners, GL_STATIC_DRAW);

    // Attribute 0 = position (2 floats), attribute 1 = texture coord (2 floats).
    // Stride = 4 floats per corner.
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    // 3) The texture that will hold one color per grid cell.
    glGenTextures(1, &gridTexture);
    glBindTexture(GL_TEXTURE_2D, gridTexture);
    // GL_LINEAR = blend between neighboring cells for a smooth look.
    // (GL_NEAREST would show each cell as a sharp square.)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    // Allocate space (no data yet). RGB, 32-bit float per channel.
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, gridW, gridH, 0, GL_RGB, GL_FLOAT, nullptr);

    return true;
}

void Renderer::uploadGrid(const std::vector<float>& rgb) {
    glBindTexture(GL_TEXTURE_2D, gridTexture);
    // Rows of 3 floats are not always 4-byte aligned in general; be safe.
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    // Replace the texture's contents with the new colors.
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, gridW, gridH, GL_RGB, GL_FLOAT, rgb.data());
}

void Renderer::draw(int windowWidth, int windowHeight, const ViewArea& area) {
    // Clear the whole window to the background color.
    glViewport(0, 0, windowWidth, windowHeight);
    glClearColor(Theme::background.r, Theme::background.g, Theme::background.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    // Then draw only inside the fluid square. glViewport tells OpenGL
    // which part of the window the -1..+1 coordinates map to. OpenGL
    // measures y from the BOTTOM, our area from the TOP, so convert.
    int bottomY = windowHeight - area.y - area.size;
    glViewport(area.x, bottomY, area.size, area.size);

    glUseProgram(shaderProgram);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, gridTexture);
    glUniform1i(glGetUniformLocation(shaderProgram, "gridColors"), 0);
    glUniform2f(glGetUniformLocation(shaderProgram, "gridSize"), (float)gridW, (float)gridH);
    glUniform2f(glGetUniformLocation(shaderProgram, "windowSize"), (float)area.size, (float)area.size);
    glUniform1i(glGetUniformLocation(shaderProgram, "showGridLines"), showGridLines ? 1 : 0);

    glBindVertexArray(vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);   // 2 triangles = 6 corners
    glBindVertexArray(0);
}

void Renderer::shutdown() {
    glDeleteTextures(1, &gridTexture);
    glDeleteBuffers(1, &vbo);
    glDeleteVertexArrays(1, &vao);
    glDeleteProgram(shaderProgram);
}
