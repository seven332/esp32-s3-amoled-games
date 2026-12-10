# Man on the Moon

A real-time space demo adapted from HomeVox's Man on the Moon for the Waveshare ESP32-S3-Touch-AMOLED-1.75C. It starts on boot and loops every 50 seconds through Earth, a starfield transit, the Moon, Mars, and Jupiter. Earth's city lights come into view along the day/night boundary as the globe turns. Playback runs offline without controls.

The CO5300 displays a centered 384 × 384 RGB565 viewport in 16-row bands. The firmware decodes five 512 × 256 textures into PSRAM at startup and reuses a spherical projection table throughout playback.

## Build and install

With ESP-IDF v5.5.5 active, run from the repository root.

```sh
python -m pip install -r games/man-on-the-moon/requirements-assets.txt
idf.py -C games/man-on-the-moon build
idf.py -C games/man-on-the-moon -p PORT flash monitor
```

The build fetches a verified upstream archive, prepares the five texture JPEGs, and embeds them. The USB flash command writes the standalone partition table on a dedicated board. The GitHub Actions package contains the bootloader, partition table, app image, flash arguments, and notices.

## Verify

```sh
cmake -S games/man-on-the-moon/tests -B build/man-on-the-moon-host -DCMAKE_BUILD_TYPE=Release
cmake --build build/man-on-the-moon-host
ctest --test-dir build/man-on-the-moon-host --output-on-failure
```

On the device, watch one loop through the return to Earth. The serial log reports each scene transition and viewport updates per second.

## Source and credits

The projection is adapted from [HomeVox's Man on the Moon](https://github.com/HomeVox/man-on-the-moon/tree/f91f62aa343823501bd9c557b6713635a82a321e). The build includes the HomeVox and M5Stack MIT notices in `build/licenses/`.

The texture preparation script uses the upstream imagery credited to NASA Blue Marble and Black Marble for Earth, NASA LRO/LROC CGI Moon Kit for the Moon, NASA/USGS Viking imagery for Mars, and NASA/JPL/Space Science Institute Cassini imagery for Jupiter.
