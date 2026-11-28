# Code organization

The refactor separates responsibilities without changing the simulation algorithms.

| Module | Responsibility |
| --- | --- |
| `main.cpp` | Construct the application and report startup errors |
| `application.hpp/.cpp` | Main loop, events, movement, and scan scheduling |
| `world.hpp/.cpp` | Initial obstacle layout and rectangle construction |
| `scan.hpp/.cpp` | Sensor settings, scan measurements, ray generation, noise |
| `geometry.hpp/.cpp` | Squared distance and nearest ray/rectangle intersection |
| `clustering.hpp/.cpp` | Ordered grouping, seam merge, minimum-size filtering |
| `occupancy.hpp/.cpp` | Grid coordinates, DDA traversal, evidence and classification |
| `renderer.hpp/.cpp` | Grid, world, vehicle, and colored measurement drawing |

Public headers live under `include/raysense`; definitions live under `src`.
Project code is in the `raysense` namespace. `raysense_core` contains the reusable
algorithm code; both the application and GoogleTest executable link it.

## Data flow

Input -> vehicle pose -> LiDAR scan -> clustering and occupancy update -> drawing.

`Application` owns the window, world, vehicle, sensor, latest clusters and map.
`LidarSensor` owns the random generator and latest scan, keeping measurements
stable between captures. `SceneRenderer` owns the reusable marker shapes.
Mapping and clustering remain free functions for straightforward testing.

## Where to edit

- Sensor range, resolution, period, noise, seed: defaults in `SensorConfig`.
- Map dimensions: defaults in `GridConfig`.
- Vehicle speed, turn speed, cluster tolerance: `application.cpp` constants.
- Obstacle placement: `world.cpp`.
- Colors and marker appearance: `renderer.cpp`.
- Evidence increments/clamps and thresholds: `occupancy.cpp`.

Controls remain W/S forward/reverse, A/D turn, M obstacle visibility, R map reset.
The map resets its evidence, then resumes observing on the next scan.
The 100 Hz requested period is still checked in the frame loop, so actual scan
frequency is bounded by frame rate. Scheduling and algorithms were not optimized
as part of this organization pass. Bounds are calculated as before, rays compute
directions per scan, mapping uses its existing temporary vectors, and grid cells
are drawn individually.

## Tests

The permanent suite covers geometry, intersections, sensor output, clustering,
grid traversal, classification and evidence updates without opening a window.
Graphics and keyboard behavior still require an interactive check.
