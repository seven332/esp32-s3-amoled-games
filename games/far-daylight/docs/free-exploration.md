# Far Daylight Free Exploration Design

The first playable experience starts in space near a rocky planet with a thin, warm-toned atmosphere. A dust cloud is visible at the edge of the view, and the star chart shows a dimmer neighboring star. Players can land, skirt the dust cloud, or fly directly to the neighboring star. Each route offers a distinct sight and a clue to follow. The world is open from the start, and the journal grows through exploration.

## Celestial Bodies and Nebulae

| Star system | Visuals and exploration |
| --- | --- |
| Warm yellow single star | Warm white daylight and clear silhouettes and shadows. A rocky surface makes a good starting point, with dry low-latitude valleys and icy moons or dust belts in outer orbits. |
| Cool red dwarf | Dim red daylight and long shadows. Close-in planets can have a scorched dayside, a twilight belt, and ice sheets on the nightside. Players can follow the day–night boundary to find sheltered terrain. |
| Binary star | Two colors of starlight are visible from afar. On suitable stable orbits, double shadows and brief eclipses give players a reason to revisit. |
| White dwarf remnant | A cool white point of light, broken dust rings, and dim outer orbits. Discoveries center on small bodies players can fly around, debris belts, and icy moons. |
| Pulsar / neutron star | A compact, high-energy core with twin blue-white relativistic polar jets that sweep across space as it rotates, standing out sharply against the AMOLED black background. |
| Black hole | A dark event-horizon shadow framed by a bright photon ring, a Doppler-beamed accretion disk, and simplified gravitational lensing of background stars. Flight stops at a safe orbital exclusion boundary. |

| Planet or moon | What is visible from orbit | What to do up close |
| --- | --- | --- |
| Wind-carved rocky planet | Copper plateaus and canyons with paths visible from above | Fly low along dry riverbeds, land on sheltered terraces, and follow flocks to sessile fan-shaped organisms. |
| Geothermal ice world | Pale blue ice caps, dark fissures, and wisps of steam | Follow fissures to hot springs, land on stable ice, and return to observe vent mist and community activity. |
| Basaltic moon | Charcoal plains, impact craters, and host-star phase illumination; visible as a phased disk in the parent planet's sky and during occasional transits or eclipses | Skim crater rims in low gravity under an airless black starry sky and land at different elevations to see the same impact feature and its exposed strata. |
| Ocean planet | Blue-green seas, island chains, and bright cloud bands | Fly over the coast, land on exposed rock shelves or small islands, and identify habitats along the tide line. |
| Ringed gas giant | Zonal cloud bands, storms, translucent rings with mutual planet–ring shadows, and moons partly hidden by the rings | Cross the ring plane at different inclinations to observe planetary shadows and lunar occultations, skimming down to an upper-atmosphere exclusion limit. |

| Small body or belt | What is visible from afar | What to do up close |
| --- | --- | --- |
| Comet | A compact icy nucleus trailed by a straight blue ion tail pointing away from the nearest star and a curved warm dust tail | Intercept its path across a system as a moving landmark and fly alongside the sunlit coma and dual tails. |
| Asteroid / debris belt | Sparse clusters of rocky and icy fragments distributed along outer orbits or ring boundaries | Weave through nearby fragments for close-range speed parallax and use dense clusters as visual route markers. |

| Nebula | Role in navigation |
| --- | --- |
| Filamentary emission nebula | Warm red rims surround a cooler interior. Approaching reveals parallax between layers of filaments. Well-defined star groups at the edge serve as landmarks. |
| Dark dust cloud | Distant stars fade on entry. Previously obscured stars come into view on exit. Players can skirt the edge or pass through the dense interior. |
| Thin-shell remnant | An arc-shaped shell with bright knots. Players can cross the shell to see its bright outer arc from inside or fly around it to watch it obscure background stars. |

Generation combines stellar lighting, orbital distance, gravity, atmosphere, and surface resources so planets of the same type offer different routes and habitats. The starting area guarantees two distinct exploration opportunities and leaves stretches of quiet space. In space flight, the HUD tracks the planet closest to the current heading (labeling distant gas giants and ringed gas giants), switches to aimed stars, moons, or comets (labeling basaltic/icy moons and comets), and warns when inside a star's corona or near its thermal limit, when skimming a gas giant's upper-atmosphere exclusion boundary, a moon's non-landable surface clearance shell, or a comet's coma/nucleus clearance boundary, or when crossing an asteroid belt, debris belt, dark dust cloud, filamentary emission nebula, or thin-shell supernova remnant. Players can release to slow down or turn toward anything interesting along the way. Each type of celestial body offers at least one distinct approach, viewpoint, or visible event.

## Biological Communities

A community has a **habitat, sessile organisms, mobile organisms, and an observable interaction**. The seed varies individual shapes, markings, counts, and locations. Local time, wind, mist, or tides determine when behaviors occur. The table gives visual prototypes for the generation rules.

| Community | Shapes and behavior | Exploration cues |
| --- | --- | --- |
| Canyon sailwing community | Amber fans grow on sheltered rock shelves. When the wind picks up, white-winged creatures turn along the canyon floor and feed near the fans. | Spot the flock from low altitude and follow it into the canyon. Land on a terrace to watch the feeding up close. |
| Hot-spring fissure community | Low cyan rings grow along warm fissures. Three-legged grazers emerge from cracks and gather on warm ground as the vent mist clears. | Mist is visible from a distance, and the rings mark the edge of the warm zone. Land and circle upwind for a clearer view of the grazers’ path. |
| Tidal filter-feeder community | Ring-shaped organisms on rock shelves open and close with the tide. Low, gliding creatures move along wet rock at low tide. | From low altitude, look for a band of color moving along the shore. Follow the tide line on foot to find the filter feeders. |

Each community has recognizable terrain, silhouettes, and movement paths. Players can spot group activity from the air and freely change their vantage point on foot. The journal records habitats, species, behaviors, and coordinates. Event scripts can time mist clearing, flocks banking, or changes in ambient sound. Players remain free to land, leave, or change course. Distinct silhouettes and movement rhythms distinguish groups, with foot, fan, and wing motion visible up close.

## First-Person Controls

- **Flight.** Hold the view to move in the direction you are looking and release to slow down. Drag sideways to turn and vertically to pitch. Slow down, turn, or change course at any point in a long flight.
- **Surface exploration.** Descend to ground level to walk along the terrain at a fixed eye height. The camera keeps its heading. Drag up and hold to lift off from the current location.
- **Observation.** The viewport gives terrain and wildlife room to be seen. The HUD shows altitude, speed, or a bearing as appropriate. Walking near a community automatically records its species and any behavior in progress.

## First Playable Scope

Generate two systems, one around a warm yellow single star and one around a cool red dwarf. Give them a wind-carved rocky planet and a geothermal ice world, respectively. Place the edge of a dark dust cloud along the route so players can fly around or through it. Each planet uses its own community rule and seed to generate sites and individuals. Players can take off from one planet, change course at the cloud edge, and reach the other to land, walk, and observe.

Test at least three routes. Fly directly to the neighboring star using the star chart, cross the dust cloud before changing course, and return to the first planet to land in a different area. Verify that terrain and wildlife can be identified by sight. Record how long it takes to find something worth changing course for and whether the routes offer distinct observations.

## Celestial Expansion Roadmap

The shipped infinite seeded universe foundation (`Amber Sun` / Copper Canyon + `Ash Moon` + ringed gas giant `Saffron Ring` + `Ivory Moon` + `Opal Comet` + dark dust cloud in `(0,0,0)`, `Ember Dwarf` / Glacier Basin in `(1,0,1)` so the starting window exposes every implemented body type for direct testing, deterministic procedural G-type/M-type star systems with analytical circular planet/moon orbits and eccentric Keplerian comet orbits, free rotation vs M-dwarf tidal locking, outer-orbit ringed gas giants with mutual shadows and upper-atmosphere exclusion, orbiting basaltic/icy moons with host-star phases, finite-star parent eclipses, ring occultation, and atmospheric parent-sky projection, system-crossing comets with tumbling icy nuclei, glowing comae, and dual ion/dust tails, interstellar dust clouds across 64-bit sector coordinates, archetype-decoupled `StarKind`/`WorldKind`/`MoonKind` metadata, bounded incremental PSRAM LRU `SpaceMaps`, and `universe-v3` multi-sector NVS persistence with simulation clock recovery) is now in place. Additional celestial body types build directly on this infinite sector generator and incremental space renderer in three phases ordered by visual/exploration impact:

1. **Phase 1 — In-system planetary and orbital variety** *(adds new `WorldKind` / orbital features directly into `generateSector()` and the incremental LRU space renderer)*:
   - **Ringed gas giant (shipped — Slice 1A, `genVersion = 2`):** deterministic outer-orbit `WorldKind::gasGiant` worlds with turbulent zonal cloud bands and storms in `SpaceMaps`, tilted analytical multi-band translucent rings with mutual planet–ring shadows, upper-atmosphere exclusion strictly inside the inner ring gap, flyby `BodyId` discovery, and space-flight HUD cues.
   - **Natural satellites / orbiting moons (shipped — Slice 1B, `genVersion = 3`):** deterministic tidally locked `MoonKind::basaltic` and `MoonKind::icy` moons orbiting rocky/ice worlds and gas giants outside ring edges, with real-time host-star phase illumination, finite-star umbra/penumbra parent-planet eclipses, front/back ring-plane occultation, parent-planet atmospheric sky projection (including solar transits and lunar eclipses), close-approach speed caps, moon SOI orbital carry, non-landable swept surface exclusion, flyby `BodyId` discovery, and space HUD targeting. Landing on cratered basaltic moons is tracked in Phase 3.
   - **Comets (shipped — Slice 1C, additive on `genVersion = 3`):** deterministic procedural (`~55%` of star systems, `BodyId` slot `48`) and curated `(0,0,0)` (`Opal Comet`) system-crossing comets on inclined eccentric Keplerian ellipses solved analytically from `Survey::clock()` (`wrapAngleRad` + 3-step Newton-Raphson, UB-free up to `1e12 s`), featuring a tumbling sunlit icy nucleus, proximity-scaled glowing coma, straight anti-solar blue ion tail, gently curved warm dust tail trailing toward the orbital wake (`-velocityDir`), close-range speed adaptation, comet SOI orbital carry, swept nucleus exclusion, flyby `BodyId` discovery, and space HUD targeting.
   - **Asteroid / debris belts (shipped — Slice 1D, additive on `genVersion = 3`):** deterministic procedural outer-orbit asteroid belts (1-world systems and unringed 2-world inner-mid gaps, `BodyId` slot `64`) and gas-giant ring-edge debris belts (`BodyId` slot `65`) via independent `saltBelts` (keeping curated `(0,0,0)` and `(1,0,1)` untouched at `t = 0`), with on-demand co-moving 3D spatial cell hashing (`belt_field.h`, zero persistent per-asteroid RAM), reusable azimuthal clumping/gap modulation for Phase 2 tidal debris rings (`#52`), two-tier distant/mid-range route-marker specks, sunlit tumbling convex 3D faceted rocky/icy polyhedra (`space_belt.cpp`) with foreground ring occlusion, gentle lateral proximity deflection and swept no-clip clearance, belt orbital carry, flyby `BodyId` discovery, and space HUD crossing cues (`hud.cpp`).
2. **Phase 2 — AMOLED stellar and nebula spectacles** *(extends `StarKind` and interstellar volume generation across sectors)*:
   - **Thin-shell supernova remnants and filamentary emission nebulae (shipped — Slice 2A + visual overhaul, additive on `genVersion = 3`):** extends `SectorDust` with `NebulaKind` (`darkDust`, `emissionFilament`, `thinShellRemnant`), regional `coarseField`-driven archetype clustering and continuous hue variation across star-free procedural sectors (keeping curated `(0,0,0)` dark dust coordinates/seed bit-exact), `maxDistantNebulae = 6` distant nebula landmarks streamed across `5×5×5` and non-selected `3×3×3` sectors, unified `128×128×2` interleaved octahedral `SpaceMaps::dust` (`32 KiB` PSRAM, `0 B` added internal data SRAM) multi-shell rendering across all three archetypes (high-contrast dark molecular silhouettes with warm backlit rims for `darkDust`, asymmetric sculpted curtains + dark dust rifts + `28`-star embedded OB clusters for `emissionFilament`, and dual-shell braided H-α/O-III Veil-style shock ribbons with limb brightening for `thinShellRemnant`), and archetype-specific space HUD cues (`hud.cpp`).
   - **Binary star systems** (dual-color starlight and mutual eclipses) and **white dwarf remnants** (compact cool-white core with broken tidal debris rings).
   - **Pulsars** (rotating twin polar jets) and **black holes** (photon ring, Doppler-beamed accretion disk, and simplified gravitational lensing).
3. **Phase 3 — New landable world biomes and surface ecosystems** *(extends terrain synthesis, communities, and `BodyId` discovery tracking across generated sectors)*:
   - **Landable airless basaltic moons:** cratered low-gravity basaltic surfaces under black starry skies with exposed strata.
   - **Ocean planets:** specular water, island chains, cloud bands, and tidal filter-feeder communities.
