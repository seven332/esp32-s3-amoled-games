# Far Daylight

An original first-person space exploration game for the Waveshare ESP32-S3 Touch AMOLED 1.75C. The [gameplay specification](docs/gameplay.md) defines open exploration, procedural planets and life, scripted events, and seamless landing and takeoff.

## Free exploration universe

Move a first-person camera through an infinite seeded sector universe starting from a curated two-system region (`Amber Sun` / Copper Canyon + outer ringed gas giant `Saffron Ring` + the interstellar dust cloud in `(0,0,0)`, and `Ember Dwarf` / Glacier Basin in `(1,0,1)`) and continuing seamlessly into deterministically generated G-type and M-type star systems, rocky canyon worlds, geothermal ice worlds, outer-orbit ringed gas giants, orbiting moons, system-crossing comets, procedural outer-orbit asteroid belts and ring-edge debris belts, and deep-space nebulae (dark dust clouds, filamentary emission nebulae with warm ionized rims and edge star clusters, and hollow thin-shell supernova remnants) across 64-bit sector coordinates. Follow terraced sandstone walls through canyon worlds, look for crevasses, warm vent plumes, and ice shards on geothermal ice worlds, weave through tilted multi-band gas giant rings and sunlit rocky/icy asteroid belts, intercept comets along eccentric trajectories, or navigate by distant glowing nebulae to cruise through layered emission filaments and luminous supernova remnant shells. Each landable world hosts seeded 3D biological communities across distinct terrain niches, with autonomous activity cycles and subtle reactions to close approach or low flyovers.

- Hold the view to advance. Drag sideways to steer, up to climb, down to descend. Release to brake.
- Flight speed adapts smoothly from low-altitude planetary flight to deep-space cruise between star systems, decelerating near planets, dust clouds, gas giant upper-atmosphere exclusion boundaries, and star coronal thermal limits. Planets revolve along circular orbits around their host stars (yellow G-type worlds and gas giants spin freely; landable red M-dwarf worlds are tidally locked), with smooth orbital and atmospheric reference-frame following during approach, landing, and walking.
- Descend to the surface and keep holding to walk. Drag up and hold from the ground to lift off from the current spot.
- In atmospheric flight, the HUD points toward the nearest community on the current world. Walk near any community to observe its 3D species and active behavior and automatically record discoveries.
- `universe-v3` NVS persistence saves `universeSeed`, `genVersion`, the simulation clock (`double` seconds), the most recent planet-fixed landing pose across any sector, and per-world `BodyId` discovery records (with periodic checkpoints while walking). Restart restores that universe, orbital/day-night phase, discoveries, and ground view at the exact surface elevation.

See the [universe specification](docs/universe.md), [free exploration design](docs/free-exploration.md), [terrain and rendering notes](docs/terrain-rendering.md), and [architecture and performance standard](docs/architecture-and-performance.md) for the coordinate layers, streaming architecture, celestial expansion roadmap, `>= 30 FPS` target, and 3-layer runtime boundary.

## Build

Activate ESP-IDF 5.5.5, then run from the repository root.

```sh
idf.py -C games/far-daylight build
idf.py -C games/far-daylight -p PORT flash monitor
```

USB flashing installs the standalone partition table. On hardware, check touch response, color order, both landing routes, and the `>= 30 FPS` canonical scene matrix over serial per the [architecture and performance standard](docs/architecture-and-performance.md).

## Host verification

```sh
cmake -S games/far-daylight/tests -B build/far-daylight-host
cmake --build build/far-daylight-host
ctest --test-dir build/far-daylight-host --output-on-failure
```

## Autonomous benchmark & visual inspection

Build and flash the 14-scene autonomous benchmark firmware (leaves default firmware with `0 B` overhead and skips NVS saves):

```sh
idf.py -C games/far-daylight -B build/far-daylight-bench -DFAR_DAYLIGHT_BENCHMARK=1 build
idf.py -C games/far-daylight -B build/far-daylight-bench -p PORT flash monitor
```

Capture bit-exact Host screenshots (`overview.png`, keyframe strips), RGB temporal-pop heatmaps, and 3D depth-reprojection terrain-drift heatmaps across the exact same 14 animated scenes:

```sh
./build/far-daylight-host/far-daylight-bench-capture --out build/bench-out --parity
```
