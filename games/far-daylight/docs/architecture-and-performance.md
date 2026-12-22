# Far Daylight Architecture and Performance Standard

This document is the authoritative performance contract, on-device measurement protocol, and 3-layer runtime architecture specification for Far Daylight (`#59` / `#60`). All runtime refactors (`#61`–`#65`) and celestial/biome expansions (`#45`, `#48`–`#55`) must satisfy the requirements below.

For rendering algorithms, cube-sphere terrain caching, biological community tiers, and `SpaceMaps` pool internals, see [Terrain and Rendering](terrain-rendering.md).

## 1. Binding `>= 30 FPS` Performance Standard

### Reference Hardware and SDK Configuration

All targets and measurements apply to the reference board documented in [Target board](../../../docs/board.md) with `games/far-daylight/sdkconfig.defaults`:

| Parameter | Setting | Source |
| --- | --- | --- |
| SoC & clock | Dual-core ESP32-S3 @ 240 MHz, `-O2` perf (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`), `CONFIG_FREERTOS_HZ=1000` | `games/far-daylight/sdkconfig.defaults` |
| Caches | 32 KiB I-Cache, 64 KiB shared D-Cache (64 B cache line) | `games/far-daylight/sdkconfig.defaults` |
| Memory | 32 MB Flash, 8 MB Octal 80 MHz PSRAM (`CONFIG_SPIRAM_USE_MALLOC=y`, `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=32768`) | `games/far-daylight/sdkconfig.defaults` |
| Main task | Core 1 (`CONFIG_ESP_MAIN_TASK_AFFINITY_CPU1=y`), `10,240 B` stack | `games/far-daylight/sdkconfig.defaults` |
| Panel & QSPI | 1.75" `466×466` CO5300 AMOLED on `SPI2_HOST`; board init `20 MHz`, raised to `40 MHz` in Far Daylight | `components/waveshare-amoled/board.h`, `games/far-daylight/main/app.cpp` |
| Touch | CST9217 at `0x5a` on `I2C_NUM_0` (`100 kHz`, `20 ms` timeout) | `components/waveshare-amoled/board.h` |
| Viewport & overlays | `384×320` viewport at `(42, 56)` (`245,760 B = 240 KiB` swapped RGB565), `bandHeight = 16` (`20` bands, `12 KiB`/band); `384×34` HUD sprite at `(42, 376)`; `98×18` top-crescent FPS sprite at `(184, 32)` (`0.5 s` cadence) | `games/far-daylight/main/scene.h`, `games/far-daylight/main/app.cpp`, `games/far-daylight/main/fps_meter.h` |

### Frame-Rate Floor and Spike Rules

- **Steady-state floor:** Every canonical scene must sustain **`>= 30.0 FPS`** (frame period **`<= 33.3 ms`**) on the reference board. Because rendering (Core 1 + Core 0 worker) and panel transfer (Core 0 display) overlap across double-buffered PSRAM framebuffers, steady-state throughput requires `max(render_ms, present_ms) <= 33.3 ms`.
- **Target stage budgets (post `#61`–`#64`):** Keep steady-state `render_ms <= 30.0 ms` (leaving `>= 3.3 ms` margin for touch polling, HUD updates, and jitter) and `present_ms <= 16.0 ms` once internal-SRAM async QSPI DMA (`#63`) replaces the synchronous register-buffer polling loop.
- **Transient spike bounds:** Incremental `SpaceMaps` baking (unified `16`-unit per-frame budget), cloud-veil traversal (`alt ∈ (99, 141) m`), and periodic `500 ms` task-watchdog yields must keep worst-case single-frame times **`<= 40.0 ms`** (`>= 25 FPS` instantaneous) with **no consecutive multi-frame stalls**. Periodic WDT yields on the Core 0 worker must happen *after* completing dispatched work, never immediately before band stealing (`#61`).
- **Persistence exception:** Synchronous `universe-v3` NVS commits occur only on touchdown (immediate), discovery-revision change, or the `30 s` walking checkpoint (`hud.h`, `app.cpp`). Non-touchdown commits coalesce while touch input is active (bounded by a `5 s` deferral cap) and run *after* `display.submitFrame()` so the freshly rendered frame enters async QSPI DMA first. Because ESP32-S3 SPI Flash writes call `spi_flash_disable_interrupts_caches_and_other_cpu()` and pause both cores regardless of FreeRTOS task, no separate internal-SRAM NVS task is spawned; commits are excluded from steady-state flight FPS averages, must not trigger during routine cruise without a discovery event, and any flash-write hitch observed on hardware must be reported separately.

### Memory, Stack, Flash, and Parity Invariants

| Resource | Invariant / Cap |
| --- | --- |
| PSRAM `SpaceMaps` pool | `<= 832 KiB` fixed LRU (`0 B` per-frame heap allocs) |
| PSRAM rendering buffers | Fixed startup allocations only (`0 B` per-frame `malloc`/`free`): double-buffered viewport framebuffers, fallback `terrainDepth`, cache-line-guarded dual-lane `BandQueue`, `TerrainCache` (with parallel front-end task/batch scratch), `StoneCache`, and `CommunityCache` (`0 B` extra internal SRAM) |
| Internal SRAM / DIRAM | Preserve `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=32768` and `48 KiB` runtime worker bands (`2 × (12 KiB px + 12 KiB depth)`); verify `heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL \| MALLOC_CAP_DMA)` and min-free internal SRAM on **both** standalone USB and EspHub OTA builds whenever changing internal buffers |
| Task stack HWMs | `>= 512 B` free HWM on `app_main` (`10,240 B`), `display` (`4,096 B`), `touch` (`3,072 B`); `>= 1,024 B` free on `RenderWorker` (`6,144 B`); keep large scratch structs off task stacks |
| Flash OTA image | Fit cleanly within a `1 MiB` factory / OTA slot with margin for future features |
| Rendering parity | Bit-exact `View::draw` (SRAM-banded) == `View::drawDirect` (PSRAM direct), and serial == dual-core == reverse-order band/strip execution (verified on host via `games/far-daylight/tests/survey_test.cpp` under Release, ASan+UBSan, and TSan) |

### `#45` Celestial Expansion Gate (`#48`–`#55`)

No future celestial body, nebula, or surface biome PR under `#45` (`#48`–`#55`) may merge unless it:

1. Meets `>= 30.0 FPS` (`<= 33.3 ms`) on the reference board in its worst-case canonical framing (close approach, sky projection, or surface observation).
2. Does not regress any existing canonical scene below `30.0 FPS`.
3. Respects all PSRAM, internal DMA SRAM, IRAM, stack HWM, Flash OTA, and bit-exact parity invariants above.
4. Keeps all new simulation and rendering code inside Layer 3 / Layer 2 (pure C++, host-testable, zero ESP-IDF / FreeRTOS / LovyanGFX dependencies).

## 2. Canonical Scene Benchmark Matrix and Measurement Protocol

### Canonical Scene Matrix

Every performance PR (`#61`–`#65`) and rendering/content expansion PR (`#48`–`#55`) evaluates the applicable scenes from this matrix on the reference board using the curated `(0,0,0)` (`Amber Sun` / Copper Canyon + `Ash Moon` + `Saffron Ring` + `Ivory Moon` + `Opal Comet` + dust cloud) and `(1,0,1)` (`Ember Dwarf` / Glacier Basin) systems:

| ID | Category | Canonical Scene & Camera Setup | Primary Workload Stressed | Target |
| --- | --- | --- | --- | --- |
| `S1` | Space | Open orbit outside cloud veil (`alt = 142–174 m` above Copper Canyon, `Ash Moon` / `Amber Sun` in view) | Baseline `drawSpace()`, strip dispatch, panel overlap | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S2` | Space | Close-up ringed gas giant (`Saffron Ring`) + orbiting `Ivory Moon` + dust cloud (`el05`, `r70`, `alt513`-equivalent viewpoints) | Multi-band translucent ring Q16 rasterizer, mutual planet/ring shadows, moon ring-occultation | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S3` | Space | Worst-case backlit ringed gas giant + host star + dust + sharp penumbra (`az210w`-equivalent) | Cold penumbra ring spans, star corona, nested 2-shell dust compositing | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S4` | Space | New-body approach triggering `SpaceMaps` incremental baking (`>= 16 px` planet/star/moon, `>= 24 px` dust; 16-unit budget) | Serial `prepareMaps()` baking spike on Core 1 | `>= 30.0 FPS` avg, spikes `<= 40.0 ms` |
| `S5` | Space | `Opal Comet` perihelion flyby (`clk = 195 s`, SOI-locked side-3/4 dual tails cruising into coma/nucleus) | Analytical cyan ion + curved Bézier warm dust tails, fused coarse glow grids, adaptive tumbling icy nucleus | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S6` | Space | Procedural `(1,-1,2)` `Pyxis-9A Belt` flight (`clk = 220 s`, weaving through sunlit rocky/icy cluster core) | On-demand spatial cell hashing, 2-tier distant/mid-range route-marker specks, convex 3D faceted polyhedra with near-plane clipping & soft deflection | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S7` | Space | Procedural `(0,0,-2)` filamentary emission nebula cold-bake approach into core (`resetSpaceMaps = true`, `120` frames) | Cold incremental `128×128×2` octahedral baking, strictly nested eccentric 2-shell emission + dark dust rifts, parallel shared-row `16×8`/`8×8`/`4×4` grid & split fast/blended IRAM tiles, `28`-star embedded OB cluster | `>= 30.0 FPS` (`<= 33.3 ms`), spikes `<= 40.0 ms` |
| `S8` | Space | Procedural `(0,0,1)` thin-shell supernova remnant cold-bake approach & shell crossing into hollow interior (`resetSpaceMaps = true`, `120` frames) | Cold incremental `128×128×2` octahedral baking, dual-shell H-α/O-III braided shock ribbons + single-channel octahedral lookup + limb brightening, parallel shared-row cold `16×8` / baked `8×8` / `4×4` grid & split fast/blended IRAM tiles, exterior star attenuation & hollow-interior dome | `>= 30.0 FPS` (`<= 33.3 ms`), spikes `<= 40.0 ms` |
| `T1` | Transition | Cloud-veil descent / ascent (`alt ∈ (99, 141) m`, partial cover `0 < cloud < 128`) on Copper Canyon or Glacier Basin | Cloud blend + atmospheric or space render + reticle | `>= 30.0 FPS` (`<= 33.3 ms`), spikes `<= 40.0 ms` |
| `A1` | Surface | Copper Canyon low flyover (`alt ≈ 20–80 m`, looking across canyon walls and horizon) | Serial CDLOD `drawTerrain()` + `BandQueue` binning + 20-band Gouraud replay + sky/sun/moon | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A2` | Surface | Copper Canyon landing & active community observation (amber fans + banking sailwings) | Close articulated 3D `drawCommunities()` + contact shadows + terrain band replay | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A3` | Surface | Geothermal ice landing (`(-1,0,1)` `Cinder-2D I` at `clk = 31466.5 s` / Glacier Basin) with active vent mist + tripod grazers | Terrain + articulated organisms + Bayer-dithered depth-tested `replayMist()` | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A-WALK` | Surface / Stability | Copper Canyon straight-ahead & curved surface walk (`Mode::walking`, `180` frames / `~32.4 m`) | Continuous CDLOD terrain geometry stability during walking (`3D` depth reprojection drift) | `>= 30.0 FPS` (`<= 33.3 ms`), low `3D` terrain drift |
| `A-LOD` | Surface / Stability | Glacier Basin approach & pull-up toward sunlit geothermal vents (`alt ~74 m -> ~18 m`, `commDist ~129 m -> ~39 m`) across `125 m`/`55 m` vent-mist tiers, `29 m` stone fade, and CDLOD thresholds | Distance-based LOD transitions, mist/stone pop suppression, and CDLOD morph stability | `>= 30.0 FPS` (`<= 33.3 ms`), no single-frame pops |
| `E*` | Expansion | New `#45` celestial body, nebula, or landable biome worst-case framing (`#48`–`#55`) | New feature shaders/geometry + existing pipeline | `>= 30.0 FPS` (`<= 33.3 ms`), zero regressions on `S1`–`A-LOD` |

### Autonomous Benchmark Firmware (`-DFAR_DAYLIGHT_BENCHMARK=1`) and Host Capture (`#75`)

The canonical 14-scene suite (`S1-SPACE`, `S2-RING`, `S3-BACKLIT`, `S4-BAKE`, `T1-CLOUD`, `A1-CANYON`, `A2-COMM`, `A3-ICEMIST`, `A-WALK`, `A-LOD`, `S5-COMET`, `S6-BELT`, `S7-EMIT`, `S8-REMNANT`) is defined once in pure Layer 3 C++ (`games/far-daylight/main/benchmark_suite.h/.cpp`) at fixed `dt = 1/30 s` and shared between ESP32-S3 and Host:

- **ESP32-S3 autonomous benchmark build (Option A, zero release overhead):** Build and flash with `idf.py -C games/far-daylight -B build/far-daylight-bench -DFAR_DAYLIGHT_BENCHMARK=1 build flash monitor`. Default firmware omits `benchmark_suite.cpp` completely (`0 B` Flash/IRAM/SRAM/PSRAM overhead). Benchmark firmware skips NVS I/O, auto-loops all 14 scenes on the production `DisplayPresenter`/`DualCoreScheduler`/`View` stack, resets `FrameProfiler` and presenter stats after each warmup, and logs per-scene `BENCH_SCENE ... PASS/FAIL` (`fps`, `avg/p95/max@f<frame>`, `cold`, `drop`, `pres`, `wait`, `c0`), `BENCH_STAGE`, `BENCH_MEM`, and per-cycle `BENCH_SUMMARY`.
- **Host screenshot, temporal-pop, and 3D terrain-drift tool (`far-daylight-bench-capture`):** Because `View::draw` is bit-exact between Host and ESP32-S3 and both run the identical fixed-`dt` `BenchmarkRunner`, running `./build/far-daylight-host/far-daylight-bench-capture --out bench-out --parity` exports a 4-column `overview.png` (`4×4` for 14 scenes), 5-frame `<id>_keyframes.png` strips, Top-2 RGB temporal-pop strips (`[F_{t-1} | F_t | 4x diff heatmap]`), and — for atmospheric scenes (`A1`–`A-LOD`) — planet-body-frame 3D depth-reprojection terrain-drift metrics and heatmaps (`Δt = 1` and `Δt = 15` frames / `0.5 s`, reporting `D15_P95m`, `D15_MAXm`, `D15>0.5%`, `<id>_drift_f<XXXX>.png`) to catch both 1-frame rendering snaps and continuous CDLOD terrain morphing during planetary movement.
- **Upgraded `FrameProfiler` (`games/far-daylight/main/frame_profiler.h`):** Adds a zero-allocation `256`-bin (`256 µs`/bin, `0..65.28+ ms`) latency histogram for `renderP95Us()`, `droppedFrames()` (`> 33,333 µs`), `renderMaxFrame()` (0-based window index correlating ESP32-S3 spikes 1:1 with Host frames), `p95`/`drop` fields in `formatCadence()`, and `benchPassed()`/`formatBenchRow()`.

### Repeatable On-Device Measurement Protocol

When reporting hardware performance in a PR or issue update:

1. **Declare build context:** State exact commit SHA, ESP-IDF version (`v5.5.5`), and build mode (`standalone USB` vs `EspHub OTA` — Wi-Fi/TLS materially affects internal SRAM headroom).
2. **Warm caches before steady-state capture:** Hold each steady-state scene (`S1`–`S3`, `A1`–`A3`) for `>= 2 s` after entering the viewpoint so `TerrainCache` and `SpaceMaps` settle, then capture `>= 5 s` of continuous telemetry (reporting mean and max/p99 frame time). For transient scenes (`S4`, `T1`), capture the full baking burst or cloud-veil dive (`alt` `145 m -> 95 m` and `95 m -> 145 m`) and report both window average and worst-frame `max_ms`.
3. **Capture the full metric set** (emitted by `FrameProfiler` once `#61` lands; prior PRs record available fields and mark uninstrumented fields explicitly):
   - **Cadence:** `fps` (presented frames/s), `render_ms` (mean & max), `present_ms` (mean & max), `wait_ms` (Core 1 wait on `output.available`).
   - **Per-stage render breakdown (ms):** `step_ms`, `serial_terrain_ms`, `serial_comm_ms`, `serial_sky_ms` (or `prepare_maps_ms` / `space_setup_ms` in space), `band_replay_ms`, `fade_ms`.
   - **Dual-core load balance:** `core0_bands` vs `core1_bands` (or `c0_pct` share of the `20` bands/strips).
   - **Memory & stack health:** `heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)`, `heap_caps_get_free_size(MALLOC_CAP_INTERNAL)`, `heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)`, `heap_caps_get_free_size(MALLOC_CAP_SPIRAM)`, and FreeRTOS `uxTaskGetStackHighWaterMark` for `app_main`, `render`, `display`, and `touch`.
4. **Never mix measured and estimated values:** Label every reported table entry explicitly as **Measured (hardware)**, **Theoretical / Calculated**, or **Pending hardware flash**.
5. **Track concrete telemetry in GitHub issues/PRs, not repository docs:** Record per-commit benchmark FPS, stage timings, queue peaks, DIRAM/PSRAM/Flash sizes, and stack HWM snapshots in the relevant GitHub issue or PR comment so this document stays focused on durable standards, protocols, and architecture invariants.

### Structural Performance Architecture

1. **Interrupt-driven internal-SRAM async QSPI DMA presentation (`#63`):** After one-time CO5300 bring-up via LovyanGFX, Layer 1 `DisplayPresenter` hands `SPI2_HOST` off to ESP-IDF `spi_master` (`SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY`, 40 MHz) with two 64 B-aligned internal-SRAM DMA ping-pong bounce buffers (`MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA`, tiered dynamically across `32/20/16/8` rows while preserving `>= 28 KiB` internal DMA reserve), moves `hud`/`fps` sprites to PSRAM in async mode, streams `CASET`/`RASET`/`RAMWR` + 4-bit `SPI_TRANS_MODE_QIO` strips so Core 0 blocks during GDMA and frees CPU time for priority-1 `RenderWorker`, and retains a synchronous LovyanGFX fallback.
2. **Parallel atmospheric/space front-end, culling, and IRAM hot-leaf replay (`#64`, `#71`, `#73`, `#77`, `#79`):** `View::draw()` prepares terrain leaf tasks (`TerrainCache::maxPatchTasks = 512`, per-level precomputed geometry LUT, tight cached `PatchEntry` convex-hull bounding-sphere culling, compact underfoot L8 CDLOD) and dispatches Phase-1 (`StoneCache`, `CommunityCache`, `prepareSky`) alongside parallel Phase-0 patch build/emit chunks (`emitPatch` defers vertex unpacking, lighting, and haze until after `allClip` and triangle clip/back-face culling; `fastRecipPos`/`fastRecipSigned` replace hot-path software `__divsf3` consistently across banded and direct paths) via `ParallelExecutor::dispatch`, links deterministic front-to-back batches into 64 B-guarded dual-lane `BandQueue` (`preparedNodeFlag` zero-`tris` Phase-0 fast path), and dispatches 20 heavy-first atmospheric bands / center-out space strips using IRAM-resident hot leaf loops (`fillGouraudTrapezoidFastNative`, `fillFlatTrapezoid`, `replayPhase0`, `fillSkyRowNative`, `copyBandSwapped`, `copyBandBlendedSwapped`, `mistPuffPreparedNative`). `scene::sphereBounds()` uses 4-plane frustum rejection and singularity-free 2D circle-tangent bounds to eliminate false full-screen sky/space bounding boxes for off-axis spheres (`center.z <= radius + nearPlane`), `atmosphereSunBand()` steps rays linearly with `fastRecipPos`, `renderStarImpl()` skips `8×8` tiles strictly occluded by nearer opaque planet globes, and `drawVentMist()` uses 3-tier distance LOD.
3. **Fused internal-SRAM band export and cloud-veil prewarm (`#62`, `#77`):** Partial cloud fades (`cloud ∈ [1, 127]`) and the flight reticle fuse directly into each worker's internal-SRAM `scene::exportBand()` (`copyBandBlendedSwapped` + clipped per-band crosshair) across both cores with zero post-join PSRAM read-modify-write; opaque `cloud == 128` whiteout frames prewarm `TerrainCache` in parallel (`View::prewarmTerrainCache()`) to suppress post-cloud cold-build spikes.
4. **Core 0 scheduling, touch cadence, and non-blocking persistence (`#61`, `#64`):** Core 0 `RenderWorker` performs its periodic `500 ms` WDT yield *after* signaling completion; `TouchService::pollPeriodMs` runs at `12 ms` (~83 Hz at `100 kHz` I²C); and `SaveTracker` coalesces non-touchdown NVS writes while touch is active (`maxDeferUs = 5 s`; touchdown immediate) so `app.cpp` commits *after* `display.submitFrame()`.

## 3. 3-Layer Decoupled Architecture Contract

To keep Far Daylight maintainable as `#61`–`#65` and `#48`–`#55` evolve — and to align with [Adding a game](../../../docs/adding-a-game.md) ("Keep rules and state separate from device I/O so gameplay can be exercised on a host") — all code is partitioned into three strict layers with one-way downward/composition dependencies:

```text
Layer 3: Game Domain (pure C++, host & ESP32)
  Survey, Sector, Terrain, UniverseSave, ViewTouch, HUD formatting,
  SpaceView, TerrainView, CommunityView, View orchestration
            │ uses (via pure C++ headers; zero ESP-IDF / FreeRTOS / LovyanGFX)
            ▼
Layer 2: Rendering Pipeline & Primitives (pure C++, host & ESP32)
  ParallelExecutor (dispatch + fork2), platform alloc/IRAM macros,
  BandQueue, Target rasterizer, internal-SRAM band export + optional post-op,
  portable runtime math/telemetry helpers (FpsMeter)
            ▲ injects ParallelExecutor & frame buffers at startup/frame seam
            │
Layer 1: ESP32-S3 Runtime (ESP-IDF / FreeRTOS / SPI DMA / I2C / NVS only)
  DisplayPresenter, DualCoreScheduler, TouchService, FrameProfiler,
  NVS persistence adapter, thin app.cpp wiring
```

### Layer Responsibilities and Allowed Dependencies

| Layer | Target Modules | Responsibilities | Allowed Dependencies | Forbidden Dependencies |
| --- | --- | --- | --- | --- |
| **Layer 1 — ESP32-S3 Runtime** | `runtime.h/.cpp` (local in `games/far-daylight/main/` during `#61`–`#71`; candidate for `components/` in `#65`), thin `app.cpp` wiring | `DisplayPresenter` (double-buffered PSRAM frames, internal-SRAM async QSPI DMA, early framebuffer handoff before HUD draw, throttled HUD/FPS overlay push), `DualCoreScheduler` (Core 0 worker lifecycle, pinning, priorities, WDT yield after work), `TouchService` (I²C polling + game-agnostic contact/gesture handoff), `FrameProfiler` (stage timers, band/queue counters, DMA SRAM & stack HWM reporting), thin NVS byte-blob adapter | ESP-IDF (`esp_timer`, `esp_heap_caps`, `spi_master`, `nvs_flash`), FreeRTOS, LovyanGFX, `waveshare-amoled`, Layer 2 decoupled runtime primitives (`parallel_executor.h`, `runtime_stats.h`, `fps_meter.h`, `touch_drag.h`, `qspi_panel_plan.h`) | Game domain types (`Survey`, `Sector`, `World`, `Terrain`, `UniverseSave`, `Controls`, `HudText` game rules) and Layer 2 scene/renderer headers (`scene.h`, `frame_profiler.h`) |
| **Layer 2 — Rendering Pipeline & Primitives** | `parallel_executor.h`, `runtime_stats.h`, `scene.h`, `raster.h`, `frame_profiler.h`, `platform_mem.h`, `fps_meter.h`, `touch_drag.h`, `qspi_panel_plan.h` | `ParallelExecutor` (`dispatch` + `fork2`), `PresentStats` / `MemorySnapshot` / `shouldRefreshHud()`, thin platform alloc (`allocPsram`, `allocInternalBand`, `freeBuffer`) and `FAR_DAYLIGHT_IRAM`/`DRAM` wrappers, `BandQueue` (with `preparedNodeFlag` zero-`tris` Phase-0 fast path), 3D rasterizer `Target`, `Rect`/`Color`/`Vec` math, internal-SRAM band byte-swap export with optional fused post-op, portable `FpsMeter` cadence counter | C++17 standard library + optional `#ifdef ESP_PLATFORM` isolated solely inside the thin platform wrapper header | `survey.h` / `Survey`, FreeRTOS, LovyanGFX, I²C, NVS |
| **Layer 3 — Game Domain** | `celestial_traits.h`, `belt_field.h`, `sector.*`, `terrain.*`, `survey.*`, `universe_save.cpp`, `view_touch.h`, `hud.*`, `space_view.h`, `space_internal.h`, `space_view.cpp`, `space_bake.cpp`, `space_ring.cpp`, `space_bodies.cpp`, `space_comet.cpp`, `space_belt.cpp`, `terrain_view.cpp`, `community_view.cpp`, `view.*` | Shared celestial trait registry (`worldTraits`/`starTraits`/`moonTraits`/`nebulaTraits`), infinite sector streaming, orbits/eclipses, reusable belt spatial-cell field (`belt_field.h`), spherical heightfield, biological communities (`CommunityCache`), `UniverseSave` binary codec (`universe_save.cpp`), touch-to-control mapping (`ViewTouch`), integer HUD formatting (`describeHud`), modular space & surface rendering (`View`, `SpaceMaps`, `StoneCache`) | C++17 standard library, Layer 2 primitives, portable `waveshare-amoled` touch-math headers (`touch-report.h`, `touch-hold.h`) | ESP-IDF (`esp_heap_caps.h`, `esp_timer.h`, `nvs.h`), FreeRTOS, LovyanGFX, SPI/I²C drivers |

### Coupling Audit & Resolution Status (`#61`–`#71`)

The pre-refactor coupling points were resolved as follows:

| File | Prior Coupling | Resolution Status |
| --- | --- | --- |
| `games/far-daylight/main/app.cpp` | Combined FreeRTOS tasks/queues (`poll`, `present`, `RenderWorker`), LovyanGFX setup/sprites, NVS persistence, and game-domain `describeHud()` + save trigger logic in one 499-line ESP-only TU | **Resolved (`#61`)**: extracted Layer 1 runtime (`runtime.h/.cpp`), pure C++ `describeHud()` (`hud.cpp`), and `SaveTracker` (`survey.h/.cpp`) |
| `games/far-daylight/main/runtime.h` | Included `scene.h`, `frame_profiler.h`, and `far_daylight::width`/`height` defaults, blocking clean `components/` extraction (`#65`) | **Resolved (`#71`)**: extracted standalone `parallel_executor.h` and `runtime_stats.h`; `DisplayConfig` uses explicit viewport dimensions with zero `scene.h`/`frame_profiler.h` includes |
| `games/far-daylight/main/view_touch.h`, `app.cpp` | `view_touch.h:3` included `survey.h` for `Controls`, and Core 0 `poll()` instantiated `ViewTouch` directly | **Resolved (`#61`)**: `TouchService` delivers game-agnostic drag state (`touch_drag.h`), mapped to `Controls` at Layer 3 |
| `games/far-daylight/main/scene.h` | Included `survey.h` and coupled panel byte-order | **Resolved (`#61`, `#62`)**: depends only on `geom.h` + `parallel_executor.h`; byte-swap lives at band export |
| `games/far-daylight/main/space_view.cpp`, `survey.cpp` | Monolithic `5,291`-line `space_view.cpp`, `survey.cpp` mixing simulation with binary save codec, and scattered binary `bool` celestial kind checks | **Resolved (`#71`)**: split into `space_internal.h` / `space_bake.cpp` / `space_ring.cpp` / `space_bodies.cpp` / `space_view.cpp`, extracted `universe_save.cpp`, and centralized `celestial_traits.h` |
| `games/far-daylight/tests/CMakeLists.txt` | Excluded `app.cpp`, leaving `describeHud()` and runtime contracts untested on host | **Resolved (`#61`–`#71`)**: `survey-loop` + `layer2-isolation` cover HUD, runtime helpers, `ParallelExecutor`, `BandQueue`, caches, traits, and modular TUs across Release/ASan/UBSan/TSan |

### Zero-Overhead Boundary Rule

Decoupling **must never regress ESP32-S3 frame rate or IRAM/SRAM budgets**:

- **Coarse-grained seams only:** Layer boundaries sit strictly at **frame** (`1` call/frame: `step`, `draw`, `present`), **stage** (`2–4` calls/frame: `fork2`, profiler hooks), or **band** (`20` calls/frame: `dispatch`, `copyBandSwapped` / fused band export) granularity — total boundary overhead **`< 1 µs`/frame**.
- **Zero dynamic dispatch in hot loops:** Never place `virtual` calls, `std::function`, indirect per-pixel callbacks, or heap allocations inside scanline rasterizers (`raster.h`), terrain patch projection (`terrain_view.cpp`), community mesh emission (`community_view.cpp`), or space/ring/moon inner loops (`space_bodies.cpp`, `space_ring.cpp`, `view.cpp`). Parameterize band export post-ops via templates or plain POD structs + function pointers invoked once per 16-row band (`20×`/frame).
- **Preserve IRAM discipline:** Keep hot leaf loops (`copyBandSwapped`, Gouraud/flat band rasterizers, ring Q16 loops, `fillPlanetPatch`) IRAM-resident and cold paths in Flash, checking `idf.py size` DIRAM impact on every performance PR.

### Cross-Game `components/` Promotion Criteria

Per [`components/README.md`](../../../components/README.md) ("Start with the Waveshare board support component and extract local helpers when a second game can reuse them. Keep game rules, level data, and game-specific rendering in the corresponding game directory"):

1. **Prove locally first (`#61`–`#71`):** Build and iterate Layer 1 runtime (`DisplayPresenter`, `DualCoreScheduler`, `TouchService`, `FrameProfiler`) inside `games/far-daylight/main/` until `>= 30 FPS` is verified on hardware across all canonical scenes.
2. **Promote only when reusable (`#65`):** Extract the Layer 1 runtime to `components/` only after the async QSPI DMA presenter and dual-core scheduler stabilize on hardware, the public header contains zero `far_daylight` or game-specific types, and a second game in `games/` can adopt it without leaking game rules or rendering pipelines into `components/`.

## 4. Phased Delivery Map (`#59`)

Concrete per-PR hardware measurements and benchmark tables are tracked in each phase's GitHub issue.

| Phase | Issue | Depends On | Primary Scope & Bottleneck Addressed | Exit Gate |
| --- | --- | --- | --- | --- |
| Phase 0 | `#60` (this spec) | None | Define `>= 30 FPS` contract, canonical scenes, measurement protocol, and 3-layer architecture | Docs merged; CI `host` + `firmware` green |
| Phase 1 | `#61` | `#60` | Separate Layer 1/2/3 (`runtime.h/.cpp`, break `scene.h -> survey.h`, unify platform alloc/IRAM macros, extract `describeHud` for host tests), fix `RenderWorker` pre-steal WDT yield, add `FrameProfiler` | Zero perf regression; full per-stage telemetry instrumented |
| Phase 2A | `#62` | `#61` | Fuse `fadeToCloud()` and `drawReticle()` into internal-SRAM band export (`0` post-join PSRAM RMW) | Post-join cloud-veil PSRAM round-trip eliminated; bit-exact parity preserved |
| Phase 2B | `#63` | `#61` | Replace Core 0 synchronous `pushImage` register loop with internal-SRAM double-buffered interrupt-driven QSPI DMA (`DisplayPresenter`) | `present_ms <= 16 ms`; Core 0 CPU freed for `RenderWorker`; internal DMA SRAM headroom preserved |
| Phase 2C | `#64` | `#61`, `#63` | Add `ParallelExecutor::fork2` + dual-lane `BandQueue` (`drawTerrain` \|\| `drawCommunities + prepareSky`), parallel Pass-3 `prepareMaps()` baking, heavy-first/center-out band order, `12 ms` touch cadence, and post-present bounded motion-coalesced NVS persistence | Parallel front-end & band scheduling landed with bit-exact parity |
| Phase 2D | `#71` | `#64` | Surface rendering optimization (`StoneCache`, `CommunityCache`, `fork2` stone split, `preparedNodeFlag` Phase-0 replay, Gouraud fast paths), `S4` bake spike capping (`starBakeUnitsPerRow = 2`, `maxBakeUs = 4500`), async `available_` early release + HUD `120 ms` bottom throttle + integer HUD formatting, float trig/clearance fast paths, and modular architecture (`parallel_executor.h`, `runtime_stats.h`, `celestial_traits.h`, `universe_save.cpp`, `space_*.cpp`) | Surface & bake optimizations verified with bit-exact parity and `0` BandQueue overflows |
| Phase 2E | `#73` | `#71` | Dynamic dual-core atmospheric front-end (`prepareTerrainFrame` + unified `ParallelExecutor::dispatch` for Phase-1 + parallel terrain `buildPatch`/`emitPatch`/`prepareGouraudFast` + deterministic front-to-back link), zero-`memcpy` `U32Alias` aligned word export/sky loops (`copyBandSwapped`, `copyBandBlendedSwapped`, IRAM SWAR `fillSkyRowNative`), 3-tier distance LOD for `drawVentMist`, and unbounded-clock (`[-1e12, +1e12] s`) exact bit-level integer `wrapUnitPhase`/`wrapAngleRad`/`communityPhase` | Dynamic parallel terrain front-end and bit-level clock phase reduction verified across Host & hardware |
| Tooling | `#75` | `#73` | Shared 10-scene Layer 3 `BenchmarkSuite` (`S1-SPACE`..`A-LOD`), zero-allocation `FrameProfiler` 256-bin `p95`/drop/worst-frame/`formatBenchRow`, `SpaceMaps::reset()`, compile-time ESP32-S3 benchmark mode (`-DFAR_DAYLIGHT_BENCHMARK=1`, `0 B` default release overhead), and Host `far-daylight-bench-capture` PNG/pop/3D-terrain-drift detector | Repeatable 10-scene on-device benchmark and Host parity/drift tooling operational |
| Phase 2F | `#77` | `#73`, `#75` | Raise `TerrainCache::maxPatchTasks` (`256 -> 512`), cache exact convex-hull `(boundCenter, boundRadius)` per `PatchEntry` for bit-exact off-screen frustum culling, tune CDLOD to a compact underfoot L8 ring (`splitK = 5.20f / morph = [6.65f, 7.55f]`, `leafSplitK = 2.70f / leafMorph = [1.90f, 2.55f]`), cull backlit star tiles behind nearer opaque planet discs, and prewarm `TerrainCache` in parallel on `cloud == 32` whiteout frames | Zero `A-WALK` serial fallback, reduced CDLOD terrain drift, bit-exact star occlusion, and cloud-seam prewarm verified |
| Phase 2G | `#79` | `#77` | Fix `scene::sphereBounds()` false full-screen bounds for off-axis `center.z <= radius + nearPlane` spheres (exact 4-plane reject + singularity-free 2D circle-tangent projection), linearize `atmosphereSunBand()` stepping, defer `emitPatch()` vertex unpack/lighting/haze past clip & back-face culling, precompute `LevelGeom[9]` LUT and replace hot-path software `__divsf3` with `fastRecipPos`/`fastRecipSigned` consistently across banded/direct paths, and keep per-commit telemetry in GitHub issues rather than docs | `A-WALK` targets `>= 30.0 FPS` (`10/10 PASS`) with bit-exact parity, non-regressed drift, and clean docs |
| Phase 3 | `#65` | `#63`, `#64`, `#71`, `#73`, `#79` | Extract proven game-agnostic Waveshare ESP32-S3 runtime into `components/` per `components/README.md` | Far Daylight (and reusing game) build & preserve `>= 30 FPS` with zero game coupling in `components/` |
