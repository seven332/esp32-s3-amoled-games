# MATTER

CubeCoders' three-minute, silent procedural 3D exhibition on the Waveshare ESP32-S3-Touch-AMOLED-1.75C. It starts on boot and loops after the final fade and one second of black. All ten scenes are rendered on the board.

The CO5300 shows a centered 384 × 256 viewport. Jet renders the original 480 × 320 composition in alternating packed fields. The adapter assembles the latest fields, composites the titles and fades, then scales and sends the viewport in RGB565 bands. The serial log reports viewport updates per second.

## Build and install

With ESP-IDF v5.5.5 active, run from the repository root.

```sh
idf.py -C games/matter build
idf.py -C games/matter -p PORT flash monitor
```

The USB flash command is for a dedicated board and writes the standalone partition table. The application and its scenes fit in one app image.

## Verify

```sh
cmake -S games/matter/tests -B build/matter-host -DCMAKE_BUILD_TYPE=Release
cmake --build build/matter-host
ctest --test-dir build/matter-host --output-on-failure
```

The host test uses upstream's full timeline verifier. On the board, watch the opening, all ten scene transitions, and the return to the opening. Check for flicker or colour errors and read the serial cadence across the loop.

## Source and notices

The build verifies pinned archives for the MIT-licensed MATTER scenes and the MIT-licensed Jet renderer. Their notices are copied to `build/licenses/`. [MATTER upstream](https://github.com/CubeCoders/JetExamples/tree/d132ff6998a2c109b93d09d46aa5ecbbce42585c/esp32-matter) · [Jet upstream](https://github.com/CubeCoders/Jet/tree/601143f95a1dfaa2ef9f5e700b462538e9aa7dcb)
