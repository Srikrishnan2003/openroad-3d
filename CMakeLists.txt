cmake_minimum_required(VERSION 3.20)
project(openroad_racer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(OPENROAD_OPTIMIZE_SIZE "Optimize binary for minimal disk footprint (size-first)" ON)

# Shared pure C++ engine + game core (zero OpenGL / window dependencies)
add_library(openroad_core STATIC
    engine/core/binary_pack.cpp
    engine/audio/audio_synth.cpp
    game/openroad/world.cpp
    game/openroad/physics.cpp
    game/openroad/traffic.cpp
)
target_include_directories(openroad_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(openroad_core PRIVATE -Wall -Wextra -Wpedantic)

if(OPENROAD_OPTIMIZE_SIZE)
    set(ORR_SIZE_FLAGS
        -ffunction-sections -fdata-sections
        -fno-exceptions -fno-rtti
        -fvisibility=hidden -fvisibility-inlines-hidden
        -fno-unwind-tables -fno-asynchronous-unwind-tables
        -flto
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        list(APPEND ORR_SIZE_FLAGS -Oz)
    else()
        list(APPEND ORR_SIZE_FLAGS -Os)
    endif()
    target_compile_options(openroad_core PRIVATE ${ORR_SIZE_FLAGS})
endif()

# Headless unit tests (engine modules + physics + traffic + hybrid loaders)
add_executable(openroad_tests game/openroad/tests_main.cpp)
target_link_libraries(openroad_tests PRIVATE openroad_core)
target_compile_options(openroad_tests PRIVATE -Wall -Wextra -Wpedantic)
if(OPENROAD_OPTIMIZE_SIZE)
    target_compile_options(openroad_tests PRIVATE ${ORR_SIZE_FLAGS})
    target_link_options(openroad_tests PRIVATE -flto -Wl,--gc-sections)
endif()

# Interactive OpenGL 3.3 Core + GLFW racer
find_package(OpenGL REQUIRED)
find_package(glfw3 3.3 REQUIRED)

add_executable(openroad_racer
    game/openroad/main.cpp
    engine/gfx/gl_loader.cpp
    engine/gfx/renderer.cpp
)
target_link_libraries(openroad_racer PRIVATE
    openroad_core
    OpenGL::GL
    glfw
)
target_compile_options(openroad_racer PRIVATE -Wall -Wextra -Wpedantic)

if(OPENROAD_OPTIMIZE_SIZE)
    target_compile_options(openroad_racer PRIVATE ${ORR_SIZE_FLAGS})
    target_link_options(openroad_racer PRIVATE -flto -Wl,--gc-sections -Wl,--strip-all)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        target_link_options(openroad_racer PRIVATE -Wl,--pack-dyn-relocs=relr)
    endif()
    if(ANDROID)
        target_link_options(openroad_racer PRIVATE -Wl,-z,max-page-size=16384 -Wl,--exclude-libs,ALL)
    endif()
endif()

enable_testing()
add_test(NAME core_unit_tests COMMAND openroad_tests)
