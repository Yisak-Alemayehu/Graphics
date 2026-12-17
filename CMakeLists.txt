# ---------------------------------------------------------------
# Fluid Lab - build script
# CMake reads this file and generates the real build files (Makefiles).
# ---------------------------------------------------------------
cmake_minimum_required(VERSION 3.16)
project(FluidLab LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to an optimized build: the simulation loops need the speed.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# ---- GLFW (vendored in third_party/glfw) ----------------------
# We only want the library, not its examples/tests/docs.
# Wayland ON, X11 OFF because this machine has no X11 dev headers.
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND  ON  CACHE BOOL "" FORCE)
set(GLFW_BUILD_X11      OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/glfw)

# ---- Our programs ---------------------------------------------
# fluidlab   = the 2D simulator
# fluidlab3d = the 3D simulator (Milestone 9)
# Both share the fluid table, the panels, the UI and the font.
find_package(Threads REQUIRED)   # the 3D simulation uses all CPU threads

set(SHARED_SOURCES
    src/panel.cpp
    src/render.cpp
    src/fluid.cpp
    src/ui.cpp
    src/font8x8.c
)
add_executable(fluidlab src/main.cpp src/views.cpp ${SHARED_SOURCES})
add_executable(fluidlab3d src/main3d.cpp src/fluid3d.cpp src/render3d.cpp ${SHARED_SOURCES})

foreach(target fluidlab fluidlab3d)
    # GLFW ships a small header-only OpenGL loader ("glad") in deps/.
    # third_party is included so font8x8.c can find font8x8/font8x8_basic.h.
    # SYSTEM = don't show compiler warnings from code we didn't write.
    target_include_directories(${target} PRIVATE src)
    target_include_directories(${target} SYSTEM PRIVATE
        third_party
        third_party/glfw/deps
    )
    target_link_libraries(${target} PRIVATE glfw Threads::Threads)

    # Tell the program where the shader files live, so we can edit
    # them without rebuilding.
    target_compile_definitions(${target} PRIVATE
        SHADER_DIR="${CMAKE_SOURCE_DIR}/shaders/"
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra)
    endif()
endforeach()
