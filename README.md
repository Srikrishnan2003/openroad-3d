# OpenRoad 3D — Storage-Efficient C++ Racing Prototype

A minimal, **zero-asset** 3D open-world racing prototype built in **C++20 + OpenGL 3.3 Core + GLFW**, inspired by how custom engines like Apex Designs' *Payback 2 / Payback 3* fit huge open worlds into tiny downloads.

## Why It's Tiny
- **No external images, 3D models, fonts, or audio files.** Everything—car, wheels, highway, terrain, sky, clouds, stars, trees, boulders, streetlamps, and the 5×7 bitmap HUD font—is generated in code/GLSL.
- **No heavy dependencies** (no Unity/Unreal, no GLM, no GLAD/GLEW—just `g++`, `OpenGL`, and `glfw3`).
- **Custom `.orr` binary world format** (`ORR1` magic, quantized `int16` delta-encoded spline control points, packed width/flags, CRC32 checksum): stores the entire **14.45 km** highway + **1,074 km²** procedural world seed in **412 bytes**.
- **Bounded-RAM LRU Chunk Streaming**: `49 / 16,384` chunks (`0.30%` of the world) live in RAM/VRAM at any time (~2 MB VRAM terrain + ~30 KB prop instances).
- **GPU Instancing**: 3 tiny base meshes (pine tree, faceted rock, streetlamp) instanced across thousands of deterministic world positions.
- **Dynamic Day/Night Lighting**: Real-time sky dome, sun, moon, stars, clouds, headlight cones, glowing streetlamps, and fog—zero baked lightmaps.

## Build & Run
```bash
sudo apt-get install libgl1-mesa-dev libglfw3-dev libx11-dev cmake g++
cmake -B build -DCMAKE_BUILD_TYPE=Release -DOPENROAD_OPTIMIZE_SIZE=ON
cmake --build build -j
./build/openroad_tests
./build/openroad_racer
```

### Controls
- `WASD` / Arrow Keys: Drive & Steer
- `Space`: Handbrake Drift
- `Shift`: Turbo Boost
- `T`: Jump Time of Day (+3h) · `P`: Pause/Resume Day/Night Cycle
- `C`: Switch Camera (Chase / Hood / Scenic High)
- `R`: Reset Car onto Highway
- `Tab`: Toggle HUD · `Esc`: Quit
