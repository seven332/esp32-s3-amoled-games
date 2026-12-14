# Far Daylight Terrain and Rendering

Winding canyons cut through layered plateaus on Copper Canyon. Fissures and snow flank the ice basin on Glacier Basin. The planet seed determines landform alignment, slope materials, nearby boulders or ice shards, and deterministic biological communities placed across suitable terrain niches. Flight and walking sample the same spherical heightfield. Gently sloped terraces around each community provide clear places to land and observe.

The terrain mesh uses a world-fixed cube-sphere CDLOD quadtree across all six cube faces (levels 0–8, 2×2-cell / 3×3-vertex patches, ~1.2–1.5 m sample spacing underfoot) so terrain vertices stay anchored in world space instead of sliding with the camera. Continuous vertex and color morphing transitions odd patch vertices smoothly into parent triangles before a coarser neighbor is reached, keeping LOD seams and cube edges crack-free without neighbor tables. Built patches are stored in an 8-way set-associative PSRAM cache (2,048 entries × 152 B = 304 KiB, invalidated on planet or seed change) holding world-relative positions and pre-lit RGB565 colors shaded from seam-free, face- and LOD-independent macro-elevation gradients; view-dependent atmospheric haze is blended during projection. Front-to-back quadtree traversal with five-plane radial-cap frustum culling feeds the shared 3D triangle rasterizer, which culls back faces for the terrain shell, skips the obscured start of each scanline span before interpolating color, and fast-paths flat-shaded facets used by rocks and wildlife. Atmospheric scenes bin projected triangles and mist puffs into a PSRAM band queue and rasterize 32-row bands in internal SRAM (48 KiB total for RGB565 pixels and 16-bit depth) before byte-swapping each band into the PSRAM framebuffer; a PSRAM full-frame depth buffer remains available as a direct fallback if band capacity or internal SRAM allocation is exhausted.

## Biological Communities

Each world places up to 16 spaced communities from its seed (minimum 115 m chord spacing, balancing local niche suitability with global spherical spread): the primary survey site plus additional niches selected for sheltered low canyon terraces on Copper Canyon and warm fissure margins on Glacier Basin. World and site seeds derive species proportions, frond or petal counts, hue shifts, and cycle timing so different seeds produce distinct communities while the same seed stays deterministic regardless of visit order.

- **Copper Canyon:** Articulated 3D amber fans sway and open in active wind phases while 3D sailwings bank along curved paths, circling overhead at rest and diving among the fans to feed.
- **Glacier Basin:** Self-luminous rim colonies pulse along warm fissures while 3D tripod grazers plant their three articulated legs onto local terrain elevations and gather to graze as geothermal mist clears.
- **LOD, shadows, and mist:** Communities use three distance tiers (distant aerial landmarks, medium simplified 3D, and close articulated 3D with read-only-depth ground contact shadows). Glacier Basin vent mist renders after all opaque terrain, rocks, and organisms using Bayer-dithered read-only depth tests so foreground ridges and creatures remain crisp in front of rising plumes.
- **Player response:** Fast low flyovers briefly scatter nearby mobile wildlife before it settles back, while walking closely causes sailwings to arc higher and tripod grazers to pause and sidestep rather than clip through the camera.

## Space Rendering

Orbital views project each planet as a sphere with a day–night boundary and an atmospheric rim. The surface map caches directional lighting over the same seeded terrain used on the ground. Large disks reuse shaded samples across adjacent screen blocks. The rim still follows the view and is resolved per pixel along the silhouette. The two stars have distinct colors and coronas, and their apparent disks grow as the camera approaches.

The dust cloud uses a seeded three-dimensional density field. It shows different layers as the camera moves and attenuates stars and planets behind it. The two lit surface maps and dust field use 160 KiB of texture data in PSRAM. The renderer samples dust every four pixels at a distance, every eight pixels on approach, and every sixteen pixels inside the volume. It interpolates light and opacity between those samples and blends them at full resolution.

## Atmosphere and Panel Transfer

When the atmosphere transition is fully opaque, the renderer fills the view with cloud color and draws the reticle. Partially covered frames still blend with the scene.

Two 64-byte-aligned PSRAM scene buffers let the renderer on Core 1 and panel transfer on Core 0 run in parallel. After panel initialization at the shared board default, `far-daylight` switches the QSPI write clock to 40 MHz and streams the viewport via LovyanGFX `pushImageDMA` (ESP32-S3 PSRAM GDMA + segmented transfer). Core 0 redraws the internal-SRAM HUD sprite while viewport DMA is in flight when text changes, yields with `vTaskDelay(1)` while `dmaBusy()` is asserted before pushing the HUD and ending the display transaction, and returns the framebuffer to the renderer only after transfer completion. Core 1 yields periodically every 500 ms instead of every frame so `IDLE1` stays fed under the task watchdog without adding per-frame tick overhead.

## On-Device Rendering Budget

Use the same camera path to check dives through clouds, low passes over canyons, downward views after landing, and community observation. Record occlusion, silhouettes, mesh seams, frame times, and touch response. Measure terrain drawing and panel transfer separately. Use those results to choose view distance and near-field sample spacing.

This repository's MATTER port and ESP32 3D Viewer offer references for banded depth buffers and overlapping rendering with panel transfer. With interlaced or banded updates, check for edge artifacts during turns and flight. [MATTER](https://github.com/seven332/esp32-s3-amoled-games/tree/main/games/matter) · [ESP32 3D Viewer](https://github.com/v-cu/esp32-3d-viewer)
