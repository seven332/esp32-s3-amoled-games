# Far Daylight Architecture and Performance Standard

This document is the authoritative performance contract, on-device measurement protocol, and 3-layer runtime architecture specification for Far Daylight (`#59` / `#60`). All runtime refactors (`#61`–`#65`) and celestial/biome expansions (`#45`, `#48`–`#55`) must satisfy the requirements below.

For rendering algorithms, cube-sphere terrain caching, biological community tiers, and `SpaceMaps` pool internals, see [Terrain and Rendering](terrain-rendering.md).

## 1. Binding `>= 30 FPS` Performance Standard

### Reference Hardware and SDK Configuration

All targets and measurements apply to the reference board documented in [Target board](../../../docs/board.md) with `games/far-daylight/sdkconfig.defaults`:

| Parameter | Verified Setting (`main @ 0c8f092`) | Source |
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

| Resource | Invariant / Cap | Verified Baseline (`main @ 0c8f092`) |
| --- | --- | --- |
| PSRAM `SpaceMaps` pool | `<= 832 KiB` fixed LRU (`0 B` per-frame heap allocs) | `725,120 B` (`708.12 KiB`, PR #58) |
| PSRAM rendering buffers | Fixed startup allocations only; no per-frame `malloc`/`free` | `2 × 240 KiB` framebuffers + `240 KiB` fallback `terrainDepth` + dual-lane `BandQueue` (`660.8 KiB` / `676,612 B`: `maxCommTris = 2048`, `maxCommNodes = 8192`, atomic Phase-0 parallel cursors) + `453.1 KiB` / `463,936 B` `TerrainCache` (`196 B` `PatchEntry` + `45.0 KiB` / `46,080 B` fixed `512`-task parallel front-end patch/batch scratch on ESP32-S3) + `8.1 KiB` `StoneCache` + `7.3 KiB` `CommunityCache` (`1.81 MiB`, or `2.50 MiB` total working set including `SpaceMaps`; `0 B` extra internal SRAM) |
| Internal SRAM / DIRAM | Preserve `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=32768`; verify `heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL \| MALLOC_CAP_DMA)` and min-free internal SRAM on **both** standalone USB and EspHub OTA builds before adding internal DMA buffers (`#63`) | Static DIRAM `111,975 / 341,760 B` (`32.76%`: `.text` `82,911 B`, `.data` `14,540 B`, `.bss` `13,496 B`); runtime worker bands `48 KiB` (`2 × (12 KiB px + 12 KiB depth)`). Under EspHub OTA with Wi-Fi/TLS active (PR #57 `5ea89c8`), measured free internal SRAM `fi = 17,415 B`, min-free `mi = 4,204 B`. Standalone USB largest DMA block is not yet measured (pending `#61`). |
| Task stack HWMs | `>= 512 B` free HWM on `app_main` (`10,240 B`), `display` (`4,096 B`), `touch` (`3,072 B`); `>= 1,024 B` free on `RenderWorker` (`6,144 B`); keep large scratch structs off task stacks | Measured HWMs (bytes free): `RenderWorker` `2,956 B` (PR #58) / `3,088 B` (PR #57), `display` `1,332 B`, `app_main` `864 B` (PR #57), `touch` unmeasured (pending `#61`); `drawSpace()` stack frame `960 B` (PR #58) |
| Flash OTA image | Fit cleanly within a `1 MiB` factory / OTA slot with margin for future features | `far-daylight.bin = 737,936 B` (`0xb4290`, `30%` free in `1 MiB` slot, PR #58) |
| Rendering parity | Bit-exact `View::draw` (SRAM-banded) == `View::drawDirect` (PSRAM direct), and serial == dual-core == reverse-order band/strip execution | Verified on host via `games/far-daylight/tests/survey_test.cpp` (Release, ASan+UBSan, TSan) |

### `#45` Celestial Expansion Gate (`#48`–`#55`)

No future celestial body, nebula, or surface biome PR under `#45` (`#48`–`#55`) may merge unless it:

1. Meets `>= 30.0 FPS` (`<= 33.3 ms`) on the reference board in its worst-case canonical framing (close approach, sky projection, or surface observation).
2. Does not regress any existing canonical scene below `30.0 FPS`.
3. Respects all PSRAM, internal DMA SRAM, IRAM, stack HWM, Flash OTA, and bit-exact parity invariants above.
4. Keeps all new simulation and rendering code inside Layer 3 / Layer 2 (pure C++, host-testable, zero ESP-IDF / FreeRTOS / LovyanGFX dependencies).

## 2. Canonical Scene Benchmark Matrix and Measurement Protocol

### Canonical Scene Matrix

Every performance PR (`#61`–`#65`) and rendering/content expansion PR (`#48`–`#55`) evaluates the applicable scenes from this matrix on the reference board using the curated `(0,0,0)` (`Amber Sun` / Copper Canyon + `Ash Moon` + `Saffron Ring` + `Ivory Moon` + dust cloud) and `(1,0,1)` (`Ember Dwarf` / Glacier Basin) systems:

| ID | Category | Canonical Scene & Camera Setup | Primary Workload Stressed | Target |
| --- | --- | --- | --- | --- |
| `S1` | Space | Open orbit outside cloud veil (`alt = 142–174 m` above Copper Canyon, `Ash Moon` / `Amber Sun` in view) | Baseline `drawSpace()`, strip dispatch, panel overlap | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S2` | Space | Close-up ringed gas giant (`Saffron Ring`) + orbiting `Ivory Moon` + dust cloud (`el05`, `r70`, `alt513`-equivalent viewpoints) | Multi-band translucent ring Q16 rasterizer, mutual planet/ring shadows, moon ring-occultation | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S3` | Space | Worst-case backlit ringed gas giant + host star + dust + sharp penumbra (`az210w`-equivalent) | Cold penumbra ring spans, star corona, dust volume compositing | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `S4` | Space | New-body approach triggering `SpaceMaps` incremental baking (`>= 16 px` planet/star/moon, `>= 24 px` dust; 16-unit budget) | Serial `prepareMaps()` baking spike on Core 1 | `>= 30.0 FPS` avg, spikes `<= 40.0 ms` |
| `T1` | Transition | Cloud-veil descent / ascent (`alt ∈ (99, 141) m`, partial cover `0 < cloud < 32`) on Copper Canyon or Glacier Basin | Cloud blend + atmospheric or space render + reticle | `>= 30.0 FPS` (`<= 33.3 ms`), spikes `<= 40.0 ms` |
| `A1` | Surface | Copper Canyon low flyover (`alt ≈ 20–80 m`, looking across canyon walls and horizon) | Serial CDLOD `drawTerrain()` + `BandQueue` binning + 20-band Gouraud replay + sky/sun/moon | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A2` | Surface | Copper Canyon landing & active community observation (amber fans + banking sailwings) | Close articulated 3D `drawCommunities()` + contact shadows + terrain band replay | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A3` | Surface | Geothermal ice landing (`(-1,0,1)` `Cinder-2D I` at `clk = 31466.5 s` / Glacier Basin) with active vent mist + tripod grazers | Terrain + articulated organisms + Bayer-dithered depth-tested `replayMist()` | `>= 30.0 FPS` (`<= 33.3 ms`) |
| `A-WALK` | Surface / Stability | Copper Canyon straight-ahead & curved surface walk (`Mode::walking`, `180` frames / `~32.4 m`) | Continuous CDLOD terrain geometry stability during walking (`3D` depth reprojection drift) | `>= 30.0 FPS` (`<= 33.3 ms`), low `3D` terrain drift |
| `A-LOD` | Surface / Stability | Glacier Basin approach & pull-up toward sunlit geothermal vents (`alt ~74 m -> ~18 m`, `commDist ~129 m -> ~39 m`) across `125 m`/`55 m` vent-mist tiers, `29 m` stone fade, and CDLOD thresholds | Distance-based LOD transitions, mist/stone pop suppression, and CDLOD morph stability | `>= 30.0 FPS` (`<= 33.3 ms`), no single-frame pops |
| `E*` | Expansion | New `#45` celestial body, nebula, or landable biome worst-case framing (`#48`–`#55`) | New feature shaders/geometry + existing pipeline | `>= 30.0 FPS` (`<= 33.3 ms`), zero regressions on `S1`–`A-LOD` |

### Autonomous Benchmark Firmware (`-DFAR_DAYLIGHT_BENCHMARK=1`) and Host Capture (`#75`)

The canonical 10-scene suite (`S1-SPACE`, `S2-RING`, `S3-BACKLIT`, `S4-BAKE`, `T1-CLOUD`, `A1-CANYON`, `A2-COMM`, `A3-ICEMIST`, `A-WALK`, `A-LOD`) is defined once in pure Layer 3 C++ (`games/far-daylight/main/benchmark_suite.h/.cpp`) at fixed `dt = 1/30 s` and shared between ESP32-S3 and Host:

- **ESP32-S3 autonomous benchmark build (Option A, zero release overhead):** Build and flash with `idf.py -C games/far-daylight -B build/far-daylight-bench -DFAR_DAYLIGHT_BENCHMARK=1 build flash monitor`. Default firmware omits `benchmark_suite.cpp` completely (`0 B` Flash/IRAM/SRAM/PSRAM overhead). Benchmark firmware skips NVS I/O, auto-loops all 10 scenes on the production `DisplayPresenter`/`DualCoreScheduler`/`View` stack, resets `FrameProfiler` and presenter stats after each warmup, and logs per-scene `BENCH_SCENE ... PASS/FAIL` (`fps`, `avg/p95/max@f<frame>`, `cold`, `drop`, `pres`, `wait`, `c0`), `BENCH_STAGE`, `BENCH_MEM`, and per-cycle `BENCH_SUMMARY`.
- **Host screenshot, temporal-pop, and 3D terrain-drift tool (`far-daylight-bench-capture`):** Because `View::draw` is bit-exact between Host and ESP32-S3 and both run the identical fixed-`dt` `BenchmarkRunner`, running `./build/far-daylight-host/far-daylight-bench-capture --out bench-out --parity` exports a 2×5 `overview.png`, 5-frame `<id>_keyframes.png` strips, Top-2 RGB temporal-pop strips (`[F_{t-1} | F_t | 4x diff heatmap]`), and — for atmospheric scenes (`A1`–`A-LOD`) — planet-body-frame 3D depth-reprojection terrain-drift metrics and heatmaps (`Δt = 1` and `Δt = 15` frames / `0.5 s`, reporting `D15_P95m`, `D15_MAXm`, `D15>0.5%`, `<id>_drift_f<XXXX>.png`) to catch both 1-frame rendering snaps and continuous CDLOD terrain morphing during planetary movement.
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
4. **Never mix measured and estimated values:** Label every table entry explicitly as **Measured (hardware)**, **Theoretical / Calculated**, or **Unmeasured (pending `#61`)**.

### Verified Pre-Optimization Baseline (`main @ 0c8f092`)

| Item / Scene | Value | Evidence Type | Source |
| --- | --- | --- | --- |
| `present_ms` at 20 MHz QSPI (pre-PR #26) | `32.2–37.8 ms` | **Measured (hardware)** | PR #26 (`a9a9746`) |
| `present_ms` at 40 MHz QSPI synchronous `pushImage` | `19.5–19.8 ms` | **Measured (hardware)** | PR #26 (`a9a9746`), PR #57 (`5ea89c8`), PR #58 (`d22c317`) |
| 40 MHz QSPI raw wire time for `245,760 B` (`245,760 / 20 MB/s`) | `12.29 ms` (~37% lower than `19.5–19.8 ms` register loop) | **Theoretical / Calculated** | Arithmetic on `384×320×2 B` at 40 MHz 4-bit QSPI |
| Dual-core ground speedup (PR #26 single-core -> PR #27 dual-core) | `50.8–51.0 ms` (`19.2–19.3 FPS`) -> `41.8–41.9 ms` (`23.3–23.4 FPS`), **`1.22×`** | **Measured (hardware)** | PR #27 (`71e9fde`) |
| `S1` Copper space steady-state (`far_cadence`, pre-moons) | `36.9–37.2 FPS` (`render_ms = 23.9–24.1 ms`, `max_ms = 25.3–28.9 ms`, `present_ms = 19.5 ms`, `wait_ms = 0.2–0.3 ms`, **`c0_pct = 15%`**) | **Measured (hardware)** | PR #57 (`5ea89c8`, EspHub OTA) |
| `S1` Space views outside cloud veil (`alt = 142–174 m`, with orbiting moons) | `30.1–36.2 FPS` (`render_ms = 23.8–29.1 ms`, overlapped `present_ms ≈ 19.7 ms`) | **Measured (hardware)** | PR #58 (`d22c317` / `main @ 0c8f092`) |
| `S2` Ringed gas giant close-ups (`ring_bench` dual-core, 7 poses: `cop151`, `el20`, `el05`, `az120`, `r70`, `y75`, `alt513`) | `19.1–30.5 ms` (`32.8–52.4` equivalent FPS) | **Measured (hardware)** | PR #57 (`5ea89c8`, isolated `ring_bench` without `present()` contention) |
| `S3` Backlit ringed gas giant + star + dust + penumbra (`az210w`, `ring_bench` dual-core) | **`34.7 ms` (`28.8` equivalent FPS)** — below `30 FPS` | **Measured (hardware)** | PR #57 (`5ea89c8`) |
| `T1` Cloud-veil transition (`alt ∈ (99, 141) m`) | **`+10–13 ms`** frame-time drop from single-core PSRAM `fadeToCloud()` | **Measured (hardware)** | Hardware profiling prior to `#59` |
| `A1` / `A2` Copper Canyon standby / low flight | **`24.5–25.9 FPS`** (`render_ms ≈ 38–41 ms`) — below `30 FPS` | **Measured (hardware)** | Hardware profiling prior to `#59` |
| `S4`, `A3` Glacier Basin vent mist, per-stage breakdown (`serial_*`, `band_replay_ms`, `fade_ms`), standalone USB `largest_free_dma_internal_bytes` | Not yet captured in `main` | **Unmeasured (pending `#61`)** | Requires `#61` `FrameProfiler` instrumentation |

### Measured Post-`#61`–`#64` Hardware Checkpoint (`f6077bd-perf`, pre-`#71`)

| Item / Scene | Value | Evidence Type | Notes |
| --- | --- | --- | --- |
| `present_ms` (async QSPI DMA `#63`) | `13.0 ms` mean | **Measured (hardware)** | Down from `19.5–19.8 ms` synchronous `pushImage`; freed Core 0 (`c0 = 49–50%`) |
| `S1` / `S2` Space steady-state | `30.9–43.9 FPS` | **Measured (hardware)** | Above `>= 30.0 FPS` contract |
| `S4` Space incremental baking spikes | `51.9–55.3 ms` worst frame | **Measured (hardware)** | Driven by `starBakeRowsPerUnit = 2` (`32` rows/frame); addressed in `#71` (`starBakeUnitsPerRow = 2` + `maxBakeUs = 4500`) |
| `A1` / `A2` Copper Canyon surface | `21.2–26.1 FPS` | **Measured (hardware)** | Still below `30.0 FPS`; addressed in `#71` (`StoneCache`, `CommunityCache`, `fork2` stone split, `preparedNodeFlag` Phase-0 replay, Gouraud fast paths) |
| Internal SRAM (`fi` / `dma_blk`) | `fi = 27.9 KB`, `dma_blk = 17.4 KB` | **Measured (hardware)** | Healthy headroom under async QSPI DMA |
| `S3`, `T1`, `A3`, and all post-`#71` on-device FPS / stage timings | Not yet captured on device | **Unmeasured (pending hardware flash)** | Must be verified on reference ESP32-S3 hardware after `#71` |

### Measured Post-`#71` Hardware Checkpoint (`8de92b0-perf`, EspHub OTA)

| Item / Scene | Value | Evidence Type | Notes |
| --- | --- | --- | --- |
| Landed geothermal ice `Cinder-2D I` (`sector=(-1,0,1)`, `alt=1 m`, `clk=31425..31466 s`, warm `TerrainCache`) | `23.8–24.0 FPS` (`ren = 39.9–40.2 ms` mean / `42.8–45.0 ms` max; `terr = 16.2–16.4 ms`, `comm = 9.9–10.5 ms`, `sky = 0.5 ms`, `band = 23.4–23.7 ms`, `fade = 0.0 ms`, `step = 1.0 ms`, `hud = 0.36 ms`) | **Measured (hardware)** | `8` steady-state 5 s windows; `band` improved `-5.5 to -6.0 ms` (`-19%`) vs `f6077bd-perf`; `q[t=576 p=543..556 fb=0 n=1064 c=75..93 cn=130..161 m=43..47]` (`fb=0` confirmed) |
| `present_ms` & dual-core balance | `pres = 12.9–13.0 ms` mean / `14.1–14.7 ms` max, `wait = 0.0/0.0 ms`, `c0 = 50%` (`1199/2400`) | **Measured (hardware)** | `async_spi=1, bounce_rows=32` |
| EspHub OTA internal SRAM / PSRAM / stacks | `fi = 26,679 B`, `mi = 7,796 B`, `dma_blk = 16,384 B`, `psram = 5,749,096 B`, `hwm[m=2040 r=3192 d=1256 t=1684]` | **Measured (hardware)** | Static DIRAM `116,843 / 341,760 B` (`34.19%` standalone) / `51.20%` (EspHub OTA with Wi-Fi/TLS) |
| Post-`#73` on-device FPS / stage timings across `S1`–`A3` & `(-1,0,1)` | Measured via `#75` 10-scene benchmark below (`b45242e-bench`) | **Measured (hardware)** | `A3-ICEMIST` `(-1,0,1)` improved from `23.8–24.0 FPS` (`8de92b0-perf`) to `33.1 FPS` (`b45242e-bench`) |

### Measured Post-`#75` 10-Scene Hardware Benchmark Baseline (`b45242e-bench`, EspHub OTA)

Three consecutive cycles on `Waveshare ESP32-S3-Touch-AMOLED-1.75C` (`main @ b45242e`, EspHub OTA with Wi-Fi settled before Cycle 1 and 150 ms flush gaps outside measurement windows) verified ±0.1 FPS repeatability, `0` `BandQueue` overflows (`fb=0`), `0` memory leaks (`psram = 5,732,708 B`), `pres = 13.5–14.2 ms` (`wait = 0.0 ms`, `async_spi=1`, `bounce_rows=32`), and `c0 = 42%–50%` (`9/10 PASS`, Cycle 2 shown):

| Scene | Verdict | FPS | Avg / P95 / Max (ms) | Cold (ms) | Drop (`>33.3ms`) | Stage Breakdown (ms) | Queue Peak | Evidence Type |
| --- | --- | ---: | --- | ---: | ---: | --- | --- | --- |
| `S1-SPACE` | PASS | `53.1` | `16.6 / 18.4 / 20.0` | `12.1` | `0/120` | `prep=0.4 setup=1.9 band=14.2` | - | **Measured (hardware)** |
| `S2-RING` | PASS | `38.0` | `24.2 / 28.4 / 33.7` | `25.5` | `1/120` | `prep=0.6 setup=1.9 band=21.5` | - | **Measured (hardware)** |
| `S3-BACKLIT` | PASS | `31.6` | `29.5 / 34.8 / 39.0` | `28.7` | `20/120` | `prep=0.5 setup=2.1 band=26.8` | - | **Measured (hardware)** |
| `S4-BAKE` | PASS | `42.6` | `21.2 / 24.3 / 25.1` | `25.1` | `0/120` | `prep=1.9 setup=1.7 band=17.4` | - | **Measured (hardware)** |
| `T1-CLOUD` | PASS | `52.6` | `16.5 / 24.1 / 32.6` | `15.9` | `0/150` | `atmo[t=2.6 b=14.4] space[p=1.5 b=12.1]` | `t=331 n=751` | **Measured (hardware)** |
| `A1-CANYON` | PASS | `38.4` | `24.0 / 31.2 / 31.8` | `46.5` | `0/150` | `terr=8.5 comm=0.9 sky=0.4 band=15.1` | `t=429 n=871` | **Measured (hardware)** |
| `A2-COMM` | PASS | `31.0` | `30.6 / 37.4 / 39.5` | `42.5` | `46/150` | `terr=13.7 comm=4.1 sky=0.3 band=16.7` | `t=594 n=906 c=171` | **Measured (hardware)** |
| `A3-ICEMIST` | PASS | `33.1` | `28.6 / 33.8 / 37.9` | `50.8` | `11/180` | `terr=12.1 comm=5.0 sky=0.3 band=16.2` | `t=385 n=817 c=420 m=21` | **Measured (hardware)** |
| `A-WALK` | **FAIL** | **`25.6`** | **`37.5 / 42.2 / 43.7`** | **`96.0`** | **`149/180`** | `terr=14.9 comm=2.0 sky=0.7 band=20.5` | `t=677 n=1354 fb=16` | **Measured (hardware)** |
| `A-LOD` | PASS | `31.9` | `29.3 / 32.3 / 33.8` | `42.9` | `1/180` | `terr=10.2 comm=3.2 sky=0.2 band=18.7` | `t=372 n=955 c=126 m=16` | **Measured (hardware)** |
| Post-`#77` on-device FPS / stage timings across all 10 scenes | Not yet captured on device | - | - | - | - | - | - | **Unmeasured (pending hardware flash)** |

### Verified Structural Root Causes (Why Surface Scenes Stall at ~25 FPS)

1. **Core 0 pinned 100% by synchronous QSPI polling (`#63` — replaced by Layer 1 async QSPI DMA):** Before `#63`, `present()` (`app.cpp:272-315`) called LovyanGFX `display.pushImage(...)`, running `Bus_SPI::writeBytes(..., use_dma=false)` — `3,840` synchronous 64 B SPI register-buffer writes with `while (*_spi_cmd_reg & SPI_USR);` busy-waits at priority 3 for `~19.5–19.8 ms`. That wasted ~37% of QSPI wire bandwidth (vs `12.29 ms` theoretical) and starved priority-1 `RenderWorker` (measured **`c0_pct = 15%`** in PR #57, limiting PR #27 ground speedup to **`1.22×`**). `#63` hands `SPI2_HOST` off from LovyanGFX `Bus_SPI` after one-time CO5300 bring-up to ESP-IDF `spi_master` (`SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY`, 40 MHz) with two 64 B-aligned internal-SRAM DMA ping-pong bounce buffers (`MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA`, tiered dynamically across `32/20/16/8` rows = `2 × 24/15/12/6 KiB` while keeping `>= 28 KiB` internal DMA reserve), moves `hud`/`fps` sprites (`29.6 KiB`) to PSRAM in async mode so tight EspHub OTA builds realize a net internal-SRAM reduction, streams `CASET`/`RASET`/`RAMWR` + 4-bit `SPI_TRANS_MODE_QIO` strips via interrupt-driven `spi_device_queue_trans` / `spi_device_get_trans_result` (`BLOCKED` on Core 0 while GDMA runs), and preserves a clean synchronous LovyanGFX fallback. On-device captures confirmed standalone USB `f6077bd-perf` (`present_ms = 13.0 ms`, `c0 = 49–50%`, `fi = 27.9 KB`, `dma_blk = 17.4 KB`) and EspHub OTA `8de92b0-perf` (`present_ms = 12.9–13.0 ms`, `c0 = 50%`, `fi = 26,679 B`, `mi = 7,796 B`, `dma_blk = 16,384 B`, `hud = 0.36 ms`).
2. **Serial front-end & band-tail stalls (`#64`, `#71`, `#73`, `#77` — parallelized via unified `ParallelExecutor::dispatch`, dual-lane `BandQueue`, stone/community caches, tight per-patch culling, and heavy-first/center-out band order):** Before `#64`, atmospheric `drawTerrain()`, `drawCommunities()`, and `prepareSky()` ran sequentially on Core 1 before `parallel_.dispatch(20)` woke Core 0, space `prepareMaps()` baked incremental/full rows serially on Core 1, and `0 -> 19` band dispatch placed heavy foreground/central bands at the join tail. `#64` added inline Layer 2 `ParallelExecutor::fork2`, split `BandQueue` into 64 B-guarded Phase-0 (terrain) and Phase-1 (communities/shadows/mists) lanes, parallelized Pass-3 `prepareMaps()` baking, and adopted `heavyFirstBand` / `centerOutBand` order. On-device `f6077bd-perf` capture showed `S1`/`S2` at `30.9–43.9 FPS`, but `A1`/`A2` surface at `21.2–26.1 FPS` (`band = 21.4–29.7 ms`, `terr = 14.3–16.4 ms` vs `comm = 8.5–10.9 ms`) and `S4` bake spikes at `51.9–55.3 ms`. `#71` moved stones (`StoneCache`) into Phase 1 alongside `CommunityCache` + `prepareSky()`, removed Phase-0 `tris[]` writes & double indirection (`preparedNodeFlag`) and first-band stepping multiplies in `replayPreparedGouraud`, capped space bake spikes (`starBakeUnitsPerRow = 2`, `maxBakeUs = 4500`), and eliminated hot-path FP64 / deep-space terrain calls; EspHub OTA `8de92b0-perf` measured landed `(-1,0,1)` at `23.8–24.0 FPS` (`terr = 16.2–16.4 ms`, `comm = 9.9–10.5 ms`, `band = 23.4–23.7 ms`, `fb = 0`). `#73` dynamically parallelizes terrain `buildPatch`/`emitPatch`/`prepareGouraudFast` across both cores alongside Phase 1 via `ParallelExecutor::dispatch`, removes `122,880` ROM `memcpy` calls/frame from `copyBandSwapped`/`copyBandBlendedSwapped`, adds IRAM SWAR `fillSkyRowNative`, 3-tier distance LOD for `drawVentMist`, and unbounded-clock integer phase reduction; hardware `b45242e-bench` verified `A3-ICEMIST` at `33.1 FPS` (`9/10 PASS`) while exposing `A-WALK` (`25.6 FPS`, `84.4%` serial fallback at `maxPatchTasks = 256`) and `S3-BACKLIT` backlit star overdraw, which `#77` addresses (`maxPatchTasks = 512`, `PatchEntry` tight bounding-sphere culling, compact underfoot L8 CDLOD, and nearer-planet star occlusion; post-`#77` hardware timings remain **Unmeasured (pending hardware flash)**).
3. **Post-join single-core PSRAM read-modify-write cloud fade (`#62` — fused into band export; `#77` — cloud-veil prewarm):** Before `#62`, after worker bands finished in internal SRAM native RGB565 and byte-swapped out to PSRAM, `fadeToCloud()` re-read and re-wrote the entire `240 KiB` PSRAM framebuffer (`480 KiB` total PSRAM traffic + two `bswap16` ops per pixel) on a single core (`+10–13 ms`), followed by post-join `drawReticle()`. `#62` fuses both into Layer 2 `scene::exportBand()` (`copyBandBlendedSwapped` + clipped per-band crosshair) across both cores with zero post-join PSRAM round-trip (`b45242e-bench` measured `T1-CLOUD` at `52.6 FPS`, `avg = 16.5 ms`, with a `32.6 ms` post-cloud cold-build spike that `#77` mitigates by prewarming `TerrainCache` in parallel on `cloud == 32` whiteout frames; post-`#77` `T1-CLOUD` hardware timings remain **Unmeasured (pending hardware flash)**).
4. **Core 0 scheduling jitter (`#61`, `#64` — mitigated):** `#61` moved Core 0 `RenderWorker` `500 ms` WDT `vTaskDelay(1)` *after* signaling completion so it no longer stalls band stealing. `#64` tunes `TouchService::pollPeriodMs` from `6 ms` (~166 Hz) to `12 ms` (~83 Hz, keeping shared `board.h` at verified `100 kHz` I²C pending hardware verification of 400 kHz), halving priority-5 Core 0 preemptions while preserving `10×` `touchSilenceUs` margin; adds bounded active-input coalescing (`maxDeferUs = 5 s`; touchdown immediate) to Layer 3 `SaveTracker`; and runs NVS encode/commit in `app.cpp` *after* `display.submitFrame()` (`0 B` extra internal SRAM).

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
| **Layer 3 — Game Domain** | `celestial_traits.h`, `sector.*`, `terrain.*`, `survey.*`, `universe_save.cpp`, `view_touch.h`, `hud.*`, `space_view.h`, `space_internal.h`, `space_view.cpp`, `space_bake.cpp`, `space_ring.cpp`, `space_bodies.cpp`, `terrain_view.cpp`, `community_view.cpp`, `view.*` | Shared celestial trait registry (`worldTraits`/`starTraits`/`moonTraits`), infinite sector streaming, orbits/eclipses, spherical heightfield, biological communities (`CommunityCache`), `UniverseSave` binary codec (`universe_save.cpp`), touch-to-control mapping (`ViewTouch`), integer HUD formatting (`describeHud`), modular space & surface rendering (`View`, `SpaceMaps`, `StoneCache`) | C++17 standard library, Layer 2 primitives, portable `waveshare-amoled` touch-math headers (`touch-report.h`, `touch-hold.h`) | ESP-IDF (`esp_heap_caps.h`, `esp_timer.h`, `nvs.h`), FreeRTOS, LovyanGFX, SPI/I²C drivers |

### Coupling Audit & Resolution Status (`#61`–`#71`)

The verified coupling points from the `main @ 0c8f092` baseline and subsequent modularization pass (`#71`) have been resolved as follows:

| File | Baseline Coupling (`main @ 0c8f092` / Pre-`#71`) | Resolution Status |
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

| Phase | Issue | Depends On | Primary Scope & Bottleneck Addressed | Exit Gate |
| --- | --- | --- | --- | --- |
| Phase 0 | `#60` (this spec) | None | Define `>= 30 FPS` contract, canonical scenes, measurement protocol, verified baseline, and 3-layer architecture | Docs merged; CI `host` + `firmware` green |
| Phase 1 | `#61` | `#60` | Separate Layer 1/2/3 (`runtime.h/.cpp`, break `scene.h -> survey.h`, unify platform alloc/IRAM macros, extract `describeHud` for host tests), fix `RenderWorker` pre-steal WDT yield, add `FrameProfiler` | Zero perf regression; full per-stage baseline + standalone/OTA DMA SRAM measured on hardware |
| Phase 2A | `#62` | `#61` | Fuse `fadeToCloud()` and `drawReticle()` into internal-SRAM band export (`0` post-join PSRAM RMW) | `T1` cloud-veil `+10–13 ms` drop eliminated; bit-exact parity preserved |
| Phase 2B | `#63` | `#61` | Replace Core 0 synchronous `pushImage` register loop with internal-SRAM double-buffered interrupt-driven QSPI DMA (`DisplayPresenter`, implemented; on-device telemetry pending hardware flash) | `present_ms <= 16 ms`; Core 0 CPU freed for `RenderWorker` (`c0_pct` rises substantially from `15%`); verified internal DMA SRAM headroom on standalone + EspHub OTA |
| Phase 2C | `#64` | `#61`, `#63` | Add `ParallelExecutor::fork2` + dual-lane `BandQueue` (`drawTerrain` \|\| `drawCommunities + prepareSky`), parallel Pass-3 `prepareMaps()` baking, heavy-first/center-out band order, `12 ms` touch cadence, and post-present bounded motion-coalesced NVS persistence | Hardware checkpoint `f6077bd-perf`: `S1`/`S2` `30.9–43.9 FPS`, `present_ms = 13.0 ms`, `c0 = 49–50%`; surface `A1`/`A2` still `21.2–26.1 FPS` and `S4` bake spikes `51.9–55.3 ms` |
| Phase 2D | `#71` | `#64` | Surface rendering optimization (`StoneCache`, `CommunityCache`, `fork2` stone split, `preparedNodeFlag` Phase-0 replay, Gouraud fast paths), `S4` bake spike capping (`starBakeUnitsPerRow = 2`, `maxBakeUs = 4500`), async `available_` early release + HUD `120 ms` bottom throttle + integer HUD formatting, float trig/clearance fast paths, and modular architecture (`parallel_executor.h`, `runtime_stats.h`, `celestial_traits.h`, `universe_save.cpp`, `space_*.cpp`) | Hardware checkpoint `8de92b0-perf`: landed `(-1,0,1)` `23.8–24.0 FPS` (`ren = 39.9–40.2 ms`, `band = 23.4–23.7 ms`, `terr = 16.2–16.4 ms`, `comm = 9.9–10.5 ms`, `fb = 0`) |
| Phase 2E | `#73` | `#71` | Dynamic dual-core atmospheric front-end (`prepareTerrainFrame` + unified `ParallelExecutor::dispatch` for Phase-1 + parallel terrain `buildPatch`/`emitPatch`/`prepareGouraudFast` + deterministic front-to-back link), zero-`memcpy` `U32Alias` aligned word export/sky loops (`copyBandSwapped`, `copyBandBlendedSwapped`, IRAM SWAR `fillSkyRowNative`), 3-tier distance LOD for `drawVentMist`, and unbounded-clock (`[-1e12, +1e12] s`) exact bit-level integer `wrapUnitPhase`/`wrapAngleRad`/`communityPhase` (eliminating `>= 4096 s` FP64 `fmod` cliff and outlined `advanceSectorAxisSlow`) | Verified on hardware via `b45242e-bench`: `A3-ICEMIST` rose from `23.8–24.0 FPS` to `33.1 FPS` (`+38%`) |
| Tooling | `#75` | `#73` | Shared 10-scene Layer 3 `BenchmarkSuite` (`S1-SPACE`..`A-LOD`), zero-allocation `FrameProfiler` 256-bin `p95`/drop/worst-frame/`formatBenchRow`, `SpaceMaps::reset()`, compile-time ESP32-S3 benchmark mode (`-DFAR_DAYLIGHT_BENCHMARK=1`, `0 B` default release overhead), and Host `far-daylight-bench-capture` PNG/pop/3D-terrain-drift detector | Hardware baseline `b45242e-bench` captured (`9/10 PASS`; exposed `A-WALK` `25.6 FPS` fallback, `S3-BACKLIT` star overdraw, `T1-CLOUD` cold burst, and CDLOD terrain drift) |
| Phase 2F | `#77` | `#73`, `#75` | Raise `TerrainCache::maxPatchTasks` (`256 -> 512`) to eliminate `A-WALK` 84% single-core fallback, cache exact convex-hull `(boundCenter, boundRadius)` per `PatchEntry` for bit-exact off-screen frustum culling, tune CDLOD to a compact underfoot L8 ring (`splitK = 5.20f / morph = [6.65f, 7.55f]`, `leafSplitK = 2.70f / leafMorph = [1.90f, 2.55f]`) cutting walking drift `70–100%` while preserving `<0.12 m` underfoot fidelity, cull backlit star tiles behind nearer opaque planet discs (`-80%` `renderStar` cost on `S3-BACKLIT`, bit-exact), and prewarm `TerrainCache` in parallel on `cloud == 32` whiteout frames (`T1-CLOUD` post-cloud builds `108 -> 8`) | Host Release/ASan/UBSan/TSan + dual ESP32-S3 builds clean; post-`#77` on-device FPS **Unmeasured (pending hardware flash)** |
| Phase 3 | `#65` | `#63`, `#64`, `#71`, `#73` | Extract proven game-agnostic Waveshare ESP32-S3 runtime into `components/` per `components/README.md` | Far Daylight (and reusing game) build & preserve `>= 30 FPS` with zero game coupling in `components/` |
