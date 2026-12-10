# Doom-compatible runtime

This standalone ESP-IDF v5.5.5 port runs compatible IWAD data on the Waveshare ESP32-S3-Touch-AMOLED-1.75C. It renders a centered 320 × 200 view and uses PSRAM for the engine heap and display buffers. The app and source tree contain no WAD data.

## Controls

- Drag on the view or in the space below it. Up and down move, left and right turn, and a diagonal drag does both. Drag farther to run.
- Hold **Fire** and drag to move or aim while firing. The **BOOT** button is a second fire input while the game runs and can be used alongside the touchscreen.
- Firing a pistol, shotgun, or chaingun can turn toward a nearby monster within eight degrees of your aim. A direct shot or manual turn takes priority.
- Tap **Use** for doors and switches, **Arms** to cycle usable weapons, **Map** for the automap, and **Strafe** to change horizontal drag to side movement.
- Tap **Menu** to open or close the menu. Drag up or down to move between entries, then tap **Select**. Prompts display **Yes** and **No**.

The power button retains its hardware behavior. This build provides local single-player input and video. Audio, multiplayer, and text entry for save-slot names are outside this port.

The title screen leads into a shuffled demo round. A credit page separates recordings, and the title returns once every recording has played. Returning to the title from the menu begins a fresh round.

## Build and package

From the repository root with the ESP-IDF environment active:

```sh
game=games/doom-runtime
assets="$PWD/build/doom-assets"
python3 "$game/prepare_assets.py" "$assets"
idf.py -C "$game" -D DOOM_ASSET_DIR="$assets" build
```

`prepare_assets.py` downloads [Freedoom Phase 1 v0.13.0](https://github.com/freedoom/freedoom/releases/tag/v0.13.0), verifies the pinned ZIP SHA-256, and prepares `doom/game.wad` and its notices. Use `--archive /path/to/freedoom-0.13.0.zip` for a cached download. To pack a compatible local IWAD, pass `--iwad /path/to/content.wad` and use a separate staging directory for that content and its notices.

To add local classic Doom 1.9 single-player recordings to the built-in demos, pass one `--demo` per `.lmp` file and write the optional demo WAD outside the data directory. Use recordings verified against the exact IWAD you plan to play.

```sh
demos="$PWD/build/attract.wad"
python3 "$game/prepare_assets.py" "$assets" --demo /path/to/run.lmp --demo-wad "$demos"
idf.py -C "$game" -D DOOM_ASSET_DIR="$assets" -D DOOM_DEMO_WAD="$demos" build
```

The demo WAD is embedded in the app, so an app-only update can change the rotation while keeping the device's data partition. Clear `DOOM_DEMO_WAD` to build with just the built-in recordings.

The packaged Phase 1 WAD goes from 28,795,076 bytes to about 11.5 MB using independent 8 KiB zlib blocks. The smaller blocks reduce the amount the game reads and decompresses during startup. The reader caches one decoded block, and compression preserves the original graphics and maps. The runtime also accepts a raw IWAD named `game.wad`.

`idf.py -C "$game" build` from a fresh build directory builds the app without an asset image. The firmware checks for `doom/game.wad` on the `data` LittleFS partition and shows a message when it cannot mount the partition or validate the container. It does not format the partition on failure.

## Install

On a **dedicated** 32 MiB board, run `idf.py -C "$game" -p PORT flash monitor` after building with `DOOM_ASSET_DIR`. This installs the standalone partition table, app and data image. A later `app-flash` uses the existing standalone partition table and preserves the files in its data partition.

To install the CI package on a dedicated board, unzip it and run `esptool.py --chip esp32s3 -p PORT write_flash @flash_args` from the extracted directory.

The standalone USB layout replaces the existing partition table and data image. An EspHub installation needs its own compatible app build and a way to place `doom/game.wad` into its existing filesystem. The packed WAD fits the known EspHub data slot. The standalone raw data image uses different geometry from that slot.

## Verify

```sh
cmake -S "$game/tests" -B build/doom-runtime-host \
  -D DOOM_TEST_IWAD="$assets/doom/game.wad"
cmake --build build/doom-runtime-host
ctest --test-dir build/doom-runtime-host --output-on-failure
```

The host suite checks input recovery and the compressed reader against raw bytes. With `DOOM_TEST_IWAD` it starts Phase 1's first level, renders frames, and moves the player from a key event. On hardware, check screen colors, movement and turning, touch fire with drag, BOOT fire while dragging, the **Use** button, menu prompts and the power key. Measure rendering rate and input latency on the device.

## Source and notices

The engine and this adapter are GPL-2.0-or-later. The build pins [DoomGeneric source](https://github.com/ozkl/doomgeneric/tree/e257a09527062bfb986b6e5e0780839b6cbd5b71). The optional Freedoom data has its own license and credits carried into the package. Keep those notices with redistributed data.
