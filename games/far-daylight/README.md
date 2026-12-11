# Far Daylight

An original first-person space exploration game for the Waveshare ESP32-S3 Touch AMOLED 1.75C. The [gameplay specification](docs/gameplay.md) defines open exploration, procedural planets and life, scripted events, and seamless landing and takeoff.

## Current prototype

Survey the copper canyon and the glacial basin, follow animal activity to a habitat, and return to orbit with a record.

- In orbit, use **Next world** to switch destinations. Hold the view to approach, then tap **Descend** when the entry corridor is in range. The destination shows its discovery count.
- Hold the scene to accelerate. Drag left or right to steer. Follow the signal indicator or the flock, then release to brake. **Land** appears below 4 m/s within 20 m of the habitat.
- **Observe** records species. Observe again during habitat activity to record feeding or a visit to the vent. The quiet interval lasts four seconds of each fourteen-second cycle. **Lift off** returns to orbit.
- Discovery flags for terrain, species, and behavior are saved per world in NVS. The visual designs, terrain, and simulated creatures are generated in code.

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
