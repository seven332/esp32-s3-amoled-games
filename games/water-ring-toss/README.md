# Water Rings

Tap the Waveshare ESP32-S3-Touch-AMOLED-1.75C screen once to send a pulse through the tank. Wait for the rings to fall back and pump again. When all six rings come to rest around the peg, tap to play another round.

## Build and install

Activate ESP-IDF **v5.5.5** and run this command from the repository root.

```sh
idf.py -C games/water-ring-toss build
```

On a dedicated USB-connected board, use `idf.py -C games/water-ring-toss -p PORT flash monitor`. The USB install writes a standalone bootloader and partition table. Use a dedicated board to preserve an existing EspHub launcher and its data.

## Physics and touch

The simulation runs at 60 Hz with single-precision Bullet 3.25. Ring rims use eight capsule colliders and keep their apertures open. A decaying local jet applies drag at twelve points around each rim, which lifts and turns the rings. A ring scores when the peg tip passes through its hole and the ring settles around the shaft. Rings can come off the peg before the round ends.

The tank walls use bounded plane contacts. Rings that come to rest sleep until a new pump or a collision wakes them.

The CST9217 uses the board's timed reset, bounded reads, write-back acknowledgement and one rotation-zero coordinate transform. An independent input task keeps touch polling separate from drawing and the simulation.

## Verification

```sh
cmake -S games/water-ring-toss/tests -B build/water-ring-host -DCMAKE_BUILD_TYPE=Release
cmake --build build/water-ring-host
ctest --test-dir build/water-ring-host --output-on-failure
```

On the board, test the center and edges, hold then release and retap, and try rapid presses with six moving rings. Set the ESP-IDF log level to Debug to read the mapped tap coordinates. The serial log reports the frame rate and separate p95 simulation, draw, flush, and report-to-flush timings, plus heap and collision-pool peaks. For a comparison build at 120 Hz, disable **Water Rings → Run physics at 60 Hz** in `idf.py menuconfig`. A high-speed recording of the screen and finger is required to measure full touch-to-visible latency.
