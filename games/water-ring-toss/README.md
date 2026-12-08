# Water Rings

Tap anywhere on the left or right half of the Waveshare ESP32-S3-Touch-AMOLED-1.75C screen to pulse the nozzle on that side. Wait for the rings to fall back, or switch sides to lift a different group. Fireworks celebrate the win once every ring settles around a peg. Tap either half to start a new round.

## Build and install

Activate ESP-IDF **v5.5.5** and run this command from the repository root.

```sh
idf.py -C games/water-ring-toss build
```

On a dedicated USB-connected board, use `idf.py -C games/water-ring-toss -p PORT flash monitor`. The USB install writes a standalone bootloader and partition table. Use a dedicated board to preserve an existing EspHub launcher and its data.

## Physics and touch

The simulation runs at 60 Hz with single-precision Bullet 3.25. Ring rims use eight capsule colliders and keep their apertures open. Each button starts its own jet with a 0.30-second exponential decay. The jets angle up and inward from the side walls. Drag at twelve points around each rim lifts and turns the rings. Near-floor return flow steers missed rings around the pegs and back within reach of the side jets. A ring scores when either peg tip passes through its hole and the ring settles around that shaft. Rings can come off before the round ends.

The six rings are about 60 pixels across when viewed broadside. The pegs stand about 80 pixels above the floor and are 132 pixels apart on the 466 × 466 display. The two nozzles sit low on the left and right walls.

The tank walls use bounded plane contacts. Rings that come to rest sleep until a new pump or a collision wakes them.

The CST9217 uses the board's timed reset, bounded reads, write-back acknowledgement and one rotation-zero coordinate transform. An independent input task keeps touch polling separate from drawing and the simulation.

## Verification

```sh
cmake -S games/water-ring-toss/tests -B build/water-ring-host -DCMAKE_BUILD_TYPE=Release
cmake --build build/water-ring-host
ctest --test-dir build/water-ring-host --output-on-failure
```

On the board, test the outer edges and both sides of the centerline, hold then release and retap, and try rapid presses with six moving rings. Check that a loose ring on the floor between the pegs drifts back within reach of a side jet and can be lifted again. Set the ESP-IDF log level to Debug to read the mapped tap coordinates. The serial log reports the frame rate and separate p95 simulation, draw, flush, and report-to-flush timings, plus heap and collision-pool peaks. For a comparison build at 120 Hz, disable **Water Rings → Run physics at 60 Hz** in `idf.py menuconfig`. A high-speed recording of the screen and finger is required to measure full touch-to-visible latency.
