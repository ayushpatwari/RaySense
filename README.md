# RaySense — 2D LiDAR Simulation Engine

RaySense is a C++20 simulation that turns virtual LiDAR scans into noisy point
clouds, obstacle clusters, and an occupancy map. Drive a vehicle through a 2D
world and inspect what its sensor observes, independently of the known obstacles.

This is a learning project focused on modern C++, geometry, perception algorithms,
and building a foundation for future 3D LiDAR processing.

## Features

- Interactive SFML window with a vehicle, rectangular obstacles, and boundary walls.
- Forward/reverse movement and rotation using delta time.
- Collision blocking with axis-aligned bounding boxes and transform rollback.
- 360° ray casting that selects the nearest obstacle intersection within range.
- Configurable sensor range, angular spacing, scan period, noise, and random seed.
- Gaussian range noise and visualization of detected surface points.
- Adaptive scan-order clustering with missing-ray checks, 360° seam merging,
  minimum cluster-size filtering, and distinct cluster colors.
- Occupancy mapping using DDA grid traversal and bounded evidence accumulation.
- Separate views for known obstacles and the map learned from sensor measurements.
- GoogleTest/CTest coverage and a Windows GitHub Actions build/test workflow.

## Controls

| Key | Action |
| --- | --- |
| W / S | Move forward / reverse along the vehicle's heading |
| A / D | Turn counterclockwise / clockwise |
| M | Show or hide known obstacles; sensing and collisions remain active |
| R | Reset accumulated occupancy evidence; subsequent scans rebuild the map |

The cyan rectangle is the vehicle, the pale center dot is the sensor, and the
white line indicates heading. Colored dots show clustered measurements. The grid
shows free space in green and occupied cells in pink; unknown cells are undrawn.
Beam-line drawing is currently disabled for a clearer points-only view.

## Technology

- C++20
- SFML 3.0.2, pinned to a source commit and built through CMake FetchContent
- CMake 3.28 or newer
- GoogleTest 1.15.2 and CTest
- GitHub Actions with MSVC on Windows

Audio and networking modules are disabled. First configuration downloads the
dependencies; an internet connection and Git are required.

## Build and run

### Windows: Visual Studio 2022

Install the Desktop development with C++ workload, CMake, and Git. From a terminal:

```powershell
git clone https://github.com/ayushpatwari/RaySense.git
cd RaySense
cmake -S . -B build/msvc -G "Visual Studio 17 2022" -A x64 -DRAYSENSE_ENABLE_TESTS=ON
cmake --build build/msvc --config Debug --parallel 4
.\build\msvc\bin\Debug\raysense.exe
ctest --test-dir build/msvc -C Debug --output-on-failure --no-tests=error
```

The MSVC workflow is configured in CI. Local verification has been performed with
Windows x64 and MSYS2 UCRT64 GCC 14.2.

### Windows: existing MSYS2 / VS Code setup

The committed `windows-debug` and `windows-release` presets use an MSYS2 UCRT64
installation at `C:/msys64/ucrt64`. Adjust the presets if your installation differs.
Ensure its `bin` directory and CMake are on PATH:

```powershell
$env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"
cmake --preset windows-debug -DRAYSENSE_ENABLE_TESTS=ON
cmake --build --preset windows-debug --parallel 4
.\build\debug\bin\raysense.exe
ctest --test-dir build/debug --output-on-failure --no-tests=error
```

The local development setup has a portable CMake under `.tools/cmake`; it is
ignored by Git and is not included in a clone. If using that copy, replace `cmake`
and `ctest` above with `.\.tools\cmake\bin\cmake.exe` and
`.\.tools\cmake\bin\ctest.exe`.

VS Code settings use this portable CMake path. For a fresh clone, set
`cmake.cmakePath` to your installed CMake executable. The supplied debugger uses
MSYS2 GDB. Ctrl+Shift+B builds and F5 builds/runs with the debugger. Close a running
instance before rebuilding if Windows reports that the executable is locked.

### Other platforms

The source uses SFML and standard C++, but Linux/macOS builds have not been verified.
Install the platform dependencies described in the
[official SFML CMake tutorial](https://www.sfml-dev.org/tutorials/3.0/getting-started/cmake/),
then configure a separate build directory:

```sh
cmake -S . -B build/local -DCMAKE_BUILD_TYPE=Debug -DRAYSENSE_ENABLE_TESTS=ON
cmake --build build/local --parallel 4
./build/local/bin/raysense
ctest --test-dir build/local --output-on-failure --no-tests=error
```

Do not reuse a build directory across different compilers or generators.

## Project structure

```text
include/raysense/        Public module headers
src/
  main.cpp              Entry point and startup error reporting
  application.cpp       Main loop, keyboard events, vehicle updates, scan scheduling
  world.cpp             Obstacle layout and shape construction
  scan.cpp              Scan generation, measurements, and range noise
  geometry.cpp          Distance and ray/rectangle intersections
  clustering.cpp        Ordered clustering, seam merging, and filtering
  occupancy.cpp         Coordinate conversion, traversal, evidence, and classification
  renderer.cpp          World, map, vehicle, and measurement visualization
tests/                  GoogleTest regression tests
docs/                   Architecture and learning notes
benchmarks/             Adaptive and brute-force clustering benchmark
assets/                 Placeholder for future assets
.github/workflows/      Windows build and test workflow
```

The algorithms are shared through `raysense_core`, which is linked by both the
application and tests. See [the architecture notes](docs/architecture.md) for the
data flow and module responsibilities.

## Settings

| Setting | Where to change it | Current default |
| --- | --- | --- |
| Sensor range | `SensorConfig` in `scan.hpp` | 250 pixels |
| Angular resolution | `SensorConfig` | 2° / 180 rays per scan |
| Scan period | `SensorConfig` | 0.01 seconds / requested 100 Hz |
| Range noise standard deviation | `SensorConfig` | 1.8 pixels |
| Random seed | `SensorConfig` | 42 |
| Map cell size and dimensions | `GridConfig` in `occupancy.hpp` | 20 pixels; 50 × 35 cells |
| Vehicle speed and turn rate | Constants in `application.cpp` | 150 pixels/s; 45°/s |
| Minimum cluster size | Constants in `application.cpp` | 3 measurements |
| Evidence increments and classification | `occupancy.cpp` | Free −0.4; hit +0.85; limits ±4 |

Units are pixels and seconds. Configuration currently lives in code rather than
an interactive settings panel.

## Tests and validation

The current suite contains **29 automated tests** covering:

- Squared distance, symmetry, negative and fractional coordinates.
- Ray intersections, corner hits, range limits, and nearest-hit selection.
- Scan direction, hit/miss behavior, reproducible noise, and measurement limits.
- Scan-order clustering, missing rays, seam merging, and minimum-size filtering.
- Grid indexing, DDA traversal, evidence limits, per-scan deduplication, and classification.

The Debug build and all 29 tests passed locally on Windows with GCC 14.2.
Window startup and normal shutdown were also checked. CI is configured to build
and run the suite with MSVC; this README does not claim an unobserved CI result.

## Clustering benchmark

The [benchmark](benchmarks/clustering_benchmark.cpp) compares the adaptive scan-order
splitter with a brute-force implementation that checks every pair of hits and groups
connected hits by flood fill. Both use the same neighbor rule. All five scans
produced identical cluster memberships.

| Rays per scan | Hits | Adaptive (µs/scan) | Brute force (µs/scan) | Speedup |
| ---: | ---: | ---: | ---: | ---: |
| 180 (default) | 119 | 1.20 | 29.62 | 24.7× |
| 360 | 239 | 3.16 | 105.10 | 33.2× |
| 720 | 477 | 5.67 | 375.13 | 66.2× |
| 1,440 | 954 | 10.74 | 1,355.44 | 126.2× |
| 2,880 | 1,907 | 28.58 | 5,257.82 | 184.0× |

Measured on Windows with GCC 14.2 in Release mode. Each row uses one scan captured
at the same pose in the default scene with noise seed 42. Times cover clustering
alone and show the median of nine batch averages per algorithm. At the default
resolution, the adaptive splitter checks at most 119 neighboring pairs while the
brute-force implementation checks all 7,021 pairs.

To repeat the measurement with the Windows MSYS2 setup above, run from the project root:

```powershell
cmake --preset windows-release
cmake --build --preset windows-release --target clustering_benchmark --parallel 4
.\build\release\clustering_benchmark.exe
```

## Current limitations

- Obstacles are axis-aligned rectangles. Vehicle collision uses enclosing AABBs,
  which can reject movement before the rotated body visibly touches a surface.
- Scan timing is checked in the rendering loop and produces at most one scan per
  frame. A requested 100 Hz does not guarantee 100 scans/s at a lower frame rate.
- The movement delta-time cap reduces jumps after stalls; it is not continuous
  collision detection or a fixed-step simulation.
- Clusters represent connected scan segments, not tracked physical object identities.
  Cluster colors can change between scans.
- Mapping assumes the vehicle pose is known. It does not implement SLAM or localization.
- Spatial indexing and sensor-data export are planned.

## Roadmap

- [x] Environment setup, graphical world, and vehicle controls
- [x] Collision blocking and ray/rectangle intersections
- [x] Noisy 360° scans and point-cloud visualization
- [x] Adaptive scan-order clustering
- [x] Evidence-based occupancy mapping and map controls
- [x] Modular source layout and automated correctness tests
- [x] Reproducible clustering benchmark
- [ ] Full-simulation performance monitoring
- [ ] Spatial indexing and optimization guided by measurements
- [ ] Binary and CSV sensor-data export
- [ ] Demonstration media and broader platform verification

Future work will be implemented incrementally, with correctness checks before
performance changes.

## References

- [SFML 3.0.2 documentation](https://www.sfml-dev.org/documentation/3.0.2/)
- [SFML CMake setup](https://www.sfml-dev.org/tutorials/3.0/getting-started/cmake/)
