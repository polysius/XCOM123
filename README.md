# XCOM123

A C++20 game engine project focused on large crowds: very high NPC density, driven by streaming data.

Status: this engine is going to be reworked from the ground up. The code here is the current state and is kept as it is.

## What is in the repository

| Folder | Contents |
|---|---|
| `src/world` | world and city code |
| `src/character`, `src/animation` | characters, skinning and animation |
| `src/render`, `shaders` | Vulkan renderer and GLSL shaders |
| `src/physics`, `src/fluid` | physics and fluid simulation |
| `src/graph`, `src/graph_editor`, `src/graph_engine` | graph model, editor and engine |
| `src/editor_ui`, `src/panel_model` | editor interface |
| `tests` | unit tests per module (animation, character, city, fluid, graph, material, physics, skinning) |
| `tools` | asset generators and a crowd benchmark (`crowd_bench`) |

## Build

CMake 3.24 or newer and a C++20 compiler. Dependencies are downloaded at configure time at pinned versions. No Vulkan SDK is needed: the Vulkan runtime comes with the GPU driver, and the shaders are compiled during the build. See `CMakeLists.txt` and `CMakePresets.json`.
