# Far Daylight Universe Layout and Coordinates

Players can keep traveling in any direction through stars, planets, moons, nebulae, and sparse stretches of deep space. The universe generates on demand, and players can return to a landing site after crossing several star systems. The playable map has no reachable boundary. Its implementation uses a finite integer address space large enough for exploration.

## Universe Distribution

| Scale | Distribution rules | Player experience |
| --- | --- | --- |
| Interstellar | A density field spanning sectors forms star clusters, sparse regions, and extended nebulae. A seed supplies candidate stars, and neighborhood constraints enforce minimum spacing. Nebulae sample a continuous field across sectors, so their density, color, and edges vary gradually. | Fly from a sparse star field into a dense region. A distant nebula can serve as a landmark the player can reach. |
| Star system | Generate the stars first (main-sequence stars, binaries, or stellar remnants such as white dwarfs, pulsars, and black holes). Then space the orbits according to star type and place planets, planetary rings, moons, comets, and debris belts. Temperature and habitat depend on the star, orbit, and atmosphere. Community diversity varies with these conditions. | Some systems offer close-up surveys. Others offer ringed gas giants, debris belts, comets, and targets best seen from orbit. |
| Routes and surfaces | Celestial bodies, distant signals, and events take their identities from the same generated features. The star chart shows candidates nearby or along the route. Physical features such as canyons and hot springs anchor surface surveys. | Change course after spotting a signal, a nebula edge, or an outer moon, then find the site that matches the clue. |

A fixed set of rules selects a starting area with a landable planet, a neighboring star, and at least two distinct discoveries while preserving naturally sparse regions. Hold the screen to move and release to slow down. Flight speed decreases near celestial bodies to give players time to observe and steer. Tune starting density and travel pace through playtesting. Measure the wait for the first discovery, the time between meaningful choices, and whether candidate sites differ in more than color.

The generator combines the world seed, generation version, and spatial address. Star systems and celestial bodies have independent, stable IDs. A planet’s ID, for example, derives from its system ID and stable orbital slot. At sector boundaries, use candidates from neighboring cells and a fixed priority to resolve placement consistently from any approach. Nebulae sample the same continuous field across sectors. Scripted events reference stable IDs for celestial bodies or terrain features. Trigger conditions depend on player actions, and distant events retain just enough state to reconstruct them.

## Coordinate Layers

A single global floating-point coordinate in meters loses precision as distance from the origin increases. That loss affects small camera movements, landing, and close-up views. Position records, local movement, and rendering use separate coordinate layers.

The shipped engine implements this multi-layer scheme across a 64-bit sector lattice (`32,768 m` per sector, local offsets normalized into `[-16,384, +16,384) m` for `<= 1 mm` float32 ULP per axis) with a curated starting pair at `(0,0,0)` (`Amber Sun` / Copper Canyon + dust cloud) and `(1,0,1)` (`Ember Dwarf` / Glacier Basin) embedded inside the infinite deterministic generator (`generateSector`). A `3×3×3` active streaming window (up to 4 stars, 4 worlds, and 1 nearest dust cloud) plus a `5×5×5` distant star-landmark ring (`maxDistantStars = 32`) stream on sector crossings, while `prepareTerrain()` defers community/terrace placement until `< 2,500 m` planetary clearance and `SpaceMaps` incrementally bakes visible bodies into bounded 6-slot PSRAM LRU pools keyed by `BodyId`.

| Layer | Representation | Purpose |
| --- | --- | --- |
| Universe address (`SectorPos`) | Three signed 64-bit sector coordinates (`SectorCoord`) and a local `Vec` normalized into `[-16,384, +16,384) m`. Out-of-range offsets wrap in `double` into neighboring sectors. | Stateless deterministic generation (`generateSector`), interstellar travel, and saves. Subtract sector coordinates in overflow-safe 64-bit integer arithmetic before converting nearby offsets to `float`. |
| Star system (`Survey` window) | Stable SplitMix64 `BodyId` derived from `(SectorCoord, slot)` and `SectorPos` centers (`3×3×3` active window + `5×5×5` distant landmarks). Future dynamic orbits will evaluate positions here against the game clock. | Locate active stars, worlds, and dust clouds, maintain coronal exclusion and lighting parallax (`< 2°`), and preserve prepared world caches across sector boundaries. |
| Planet and surface (`World` local) | `BodyId` and planet-center-relative `Vec` coordinates (`site`, `Community::site`, `surfaceRel`). Terrain uses a world-fixed cube-sphere CDLOD quadtree (`~1.2–1.5 m` underfoot) with lazy `ensureTerrain()`. | Keep viewpoints, terrain meshes, flora/fauna, and landing poses anchored at sub-millimeter precision at any 64-bit sector coordinate, including planets straddling sector seams and poles. |
| Rendering (`Camera`) | Positions subtracted relative to `Camera::position` (`SectorPos`) each frame into camera-relative `float32`; `SpaceMaps` incrementally bakes visible worlds/stars/dust into bounded PSRAM LRU slots with analytic fallback before completion. | Keep local terrain detail crisp alongside nearby active bodies, distant `5×5×5` star landmarks, and nebulae without sector-crossing bake stalls. |

When crossing sector boundaries or shifting between space and atmospheric reference frames, position, orientation, and velocity transform continuously at the same simulation instant without discontinuities. Versioned `universe-v2` NVS persistence (`84–660 B`, CRC-32 checked) saves `universeSeed`, `genVersion`, the most recent planet-fixed landing pose (`SectorCoord`, `BodyId`, unit surface normal, tangent forward heading), and a fixed-capacity (`64`-entry LRU) `BodyId` discovery table so restarting restores the exact ground view and discoveries from any sector while cleanly ignoring blank or legacy NVS keys.

## Acceptance Tests

1. Cross positive and negative sector boundaries along all 6 axes, change the order of entry, and revisit a system. Compare celestial `BodyId`s, positions, names, and dust clouds. Save via `universe-v2` and restart to verify that `universeSeed`, `SectorCoord`, `BodyId`, landing point, heading, and per-world discoveries match.
2. Run the same precision tests near `(0,0,0)` and in distant positive/negative sectors (including planets straddling a `±16,384 m` seam). Check the horizon and viewpoint for jumps while entering the atmosphere, climbing away before touchdown, landing, and walking across reference frames. Inspect the poles and terrain tile seams.
3. Verify bounded PSRAM LRU `SpaceMaps` eviction, apparent-size bake gating, incremental-vs-full bake parity, and serial/dual-core/banded parity on host; on hardware, fly routes between star regions to measure discovery pacing, route-choice cadence, and longest frame during sector crossings.

Define coordinate layers, `genVersion`, and `universe-v2` schema explicitly so future orbital mechanics, scripted events, or celestial body additions remain verifiable for world consistency and save compatibility.
