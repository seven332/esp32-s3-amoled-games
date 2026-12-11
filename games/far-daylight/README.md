# Far Daylight

An original first-person space exploration game for the Waveshare ESP32-S3 Touch AMOLED 1.75C. The [gameplay specification](docs/gameplay.md) defines open exploration, procedural planets and life, scripted events, and seamless landing and takeoff.

## Free exploration prototype

Fly between two seeded star systems, traverse the dust cloud, and land independently of the habitat marker. Follow terraced sandstone walls through Copper Canyon or look for crevasses and ice shards in Glacier Basin. The two worlds have distinct wildlife. The Probe has a modeled exterior, and the walking view includes animated suit geometry.

- Hold the view to advance. Drag sideways to steer, up to climb, down to descend. Release to brake. Select another bearing or toggle cruise in deep space.
- Approach a surface slowly and point down. The ship lands when ground contact is slow and the slope is suitable. Point up and hold to take off from the current spot.
- Tap **Leave ship** after landing. Hold and drag to walk and look, return to your ship, and tap **Board** within reach. Use **Observe** near a habitat to record species and active behavior.
- Discovery flags and the most recent safe parking position are saved in NVS. Restart resumes at the saved coordinates and places the ship at the current ground elevation.

This prototype uses a compact, two-system coordinate space and simplified suit geometry and habitat cycles. The [universe specification](docs/universe.md) describes the larger streaming world.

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
