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

The current two-system prototype keeps every body coordinate within `±32,768 m` per axis (`<= 2 mm` 32-bit float ULP), leaving room inside both existing systems for Phase 1 additions such as moons, a ringed gas giant, comets, and debris belts (see [Free Exploration Design](free-exploration.md)). Scaling beyond two systems to three or more full star systems triggers the multi-layer coordinate scheme below.

| Layer | Representation | Purpose |
| --- | --- | --- |
| Universe address | Three signed 64-bit sector coordinates and an offset within the sector. Normalize out-of-range offsets into neighboring sectors. | Route planning, generation, interstellar travel, and saves. Subtract nearby sector coordinates as integers before converting to local distances. |
| Star system | System ID and local position. Evaluate orbits using the game clock. Calculate positions at lower frequency with higher precision when needed. | Locate planets and moons and decide when to switch to a reference frame moving with a body. |
| Planet and surface | Planet ID and planet-fixed coordinates. Terrain tiles derive from a shared spherical addressing scheme. Low flight, walking, and terrain collision use a nearby, meter-scale origin. | Keep viewpoints and communities aligned with the rotating surface. Preserve continuity at the poles, across the longitude seam, and between tiles. |
| Rendering | Calculate positions relative to the camera each frame. Rasterize nearby geometry with 32-bit floats and draw distant bodies by viewing direction and angular size. | Keep local terrain detail visible alongside distant planets, stars, and nebulae. |

Convert **position, orientation, and velocity** at the same simulation instant when switching reference frames. The velocity conversion must account for the moving origin and planetary rotation. Use different entry and exit thresholds to prevent repeated switching at a single altitude. When shifting the local origin, transform the camera, active organisms, collision volumes, and event anchors together. Stable IDs and saved addresses stay fixed. Save the most recent landing pose in planet-fixed coordinates.

## Acceptance Tests

1. Cross positive and negative sector boundaries, change the order of entry, and revisit a system. Compare celestial IDs, positions, orbits, and nebula edges. Save and restart to verify that the landing point and view match.
2. Run the same precision tests near the start and in a distant system. Check the horizon and viewpoint for jumps while entering the atmosphere, climbing away before touchdown, landing, and walking across reference frames. Inspect the poles and terrain tile seams.
3. Fly a route between star regions on the device. Measure the time to the first noteworthy discovery, the interval between meaningful route choices, and the longest frame caused by nearby generation. Use these measurements to tune content distribution and long-distance flight speed.

Set sector size, orbital scale, and long-distance flight speed after measuring the prototype. Define coordinate layers and generation addresses first so changes to those values can be checked for world consistency and effects on saves.
