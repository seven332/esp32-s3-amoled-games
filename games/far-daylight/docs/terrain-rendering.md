# Far Daylight Terrain and Rendering

Winding canyons cut through layered plateaus on Copper Canyon. Fissures and snow flank the ice basin on Glacier Basin. The planet seed determines landform alignment, slope materials, and nearby boulders or ice shards. Flight and walking sample the same spherical heightfield. A gently sloped area near each survey site provides a place to observe.

The terrain mesh is dense nearby and uses wider sample spacing farther away. Projection uses the camera's actual pitch and heading, so nearby slopes can hide distant valleys. The renderer culls back faces and skips the obscured start of each scanline span before interpolating color. Lighting follows the slope orientation, and distant terrain blends into atmospheric haze. Terrain and nearby surface features share the RGB565 framebuffer and a 16-bit depth buffer in PSRAM.

## Space Rendering

Orbital views project each planet as a sphere with a day–night boundary and an atmospheric rim. The surface map caches directional lighting over the same seeded terrain used on the ground. Large disks reuse shaded samples across adjacent screen blocks. The rim still follows the view and is resolved per pixel along the silhouette. The two stars have distinct colors and coronas, and their apparent disks grow as the camera approaches.

The dust cloud uses a seeded three-dimensional density field. It shows different layers as the camera moves and attenuates stars and planets behind it. The two lit surface maps and dust field use 160 KiB of texture data in PSRAM. The renderer samples dust every four pixels at a distance, every eight pixels on approach, and every sixteen pixels inside the volume. It interpolates light and opacity between those samples and blends them at full resolution.

## Atmosphere and Panel Transfer

When the atmosphere transition is fully opaque, the renderer fills the view with cloud color and draws the reticle. Partially covered frames still blend with the scene.

Two scene buffers let the renderer and panel transfer run on separate cores. A buffer returns to the renderer after the display task finishes reading it. The display task draws and transfers the HUD only when its text changes.

## On-Device Rendering Budget

Use the same camera path to check dives through clouds, low passes over canyons, downward views after landing, and community observation. Record occlusion, silhouettes, mesh seams, frame times, and touch response. Measure terrain drawing and panel transfer separately. Use those results to choose view distance and near-field sample spacing.

This repository's MATTER port and ESP32 3D Viewer offer references for banded depth buffers and overlapping rendering with panel transfer. With interlaced or banded updates, check for edge artifacts during turns and flight. [MATTER](https://github.com/seven332/esp32-s3-amoled-games/tree/main/games/matter) · [ESP32 3D Viewer](https://github.com/v-cu/esp32-3d-viewer)
