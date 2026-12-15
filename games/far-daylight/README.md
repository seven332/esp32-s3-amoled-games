# Far Daylight

An original first-person space exploration game for the Waveshare ESP32-S3 Touch AMOLED 1.75C. The [gameplay specification](docs/gameplay.md) defines open exploration, procedural planets and life, scripted events, and seamless landing and takeoff.

## Free exploration prototype

Move a first-person camera between two seeded star systems (`Amber Sun` / Copper Canyon and `Ember Dwarf` / Glacier Basin), across the interstellar dust cloud, around rotating 3D stars and their coronal exclusion boundaries, and down to the surface. Follow terraced sandstone walls through Copper Canyon or look for crevasses, warm vent plumes, and ice shards in Glacier Basin. Each world hosts seeded 3D biological communities across distinct terrain niches, with autonomous activity cycles and subtle reactions to close approach or low flyovers.

- Hold the view to advance. Drag sideways to steer, up to climb, down to descend. Release to brake.
- Flight speed adapts smoothly from low-altitude planetary flight to deep-space cruise between star systems, decelerating near planets, dust clouds, and star coronal thermal limits.
- Descend to the surface and keep holding to walk. Drag up and hold from the ground to lift off from the current spot.
- In atmospheric flight, the HUD points toward the nearest community on the current world. Walk near any community to observe its 3D species and active behavior and automatically record discoveries.
- Discovery flags and the most recent landing pose are saved in NVS. Restart restores that view at the current ground elevation.

This prototype uses a compact, two-system coordinate space and simplified habitat cycles. The [universe specification](docs/universe.md) describes the larger streaming world.

## Build

Activate ESP-IDF 5.5.5, then run from the repository root.

```sh
idf.py -C games/far-daylight build
idf.py -C games/far-daylight -p PORT flash monitor
```

USB flashing installs the standalone partition table. On hardware, check touch response, color order, both landing routes, and viewport cadence over serial.

## Host verification

```sh
cmake -S games/far-daylight/tests -B build/far-daylight-host
cmake --build build/far-daylight-host
ctest --test-dir build/far-daylight-host --output-on-failure
```
