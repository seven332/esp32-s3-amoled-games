# Far Daylight Gameplay Design

Far Daylight is a first-person open-world space exploration game. Players control the camera directly as they travel through star systems and nebulae in a universe generated on demand. They can choose a planet, fly from orbit to the surface, explore on foot, and take off again. The journal records the places, species, and behaviors they see. Players decide where to go next. [Universe Layout and Coordinates](universe.md)

## Free Exploration in Space and on the Surface

The first playable route, celestial bodies, biological communities, and controls are described in the [Free Exploration Design](free-exploration.md).

| Setting | What players can do |
| --- | --- |
| Space | Change heading and speed, skim past planets, fly around them, or choose another destination. Visible celestial bodies can be reached in flight. The star chart, scans, and heading cues inform the player's choice. |
| Atmosphere and low altitude | Enter the atmosphere from any reachable direction. Fly over terrain, circle to observe, choose a landing site, or climb back into space. Approach the same community from different directions. |
| Surface | Descend to the terrain below and continue on foot. Cross ridges, canyons, and basins, then take off from the current location. Survey sites provide guidance, and procedural terrain determines ground elevation. |

The core loop is **spot a clue → fly there → observe or sample → record the discovery → keep exploring**. Players can change course, skip a survey, wander, or revisit earlier landing sites. Space and surface exploration are available from the start. Journal entries accumulate by location and species so players can review clues and discoveries. A journal entry can be completed on the same planet.

## Landing and Takeoff

As the player approaches from space, the planet grows in the view. Atmosphere, haze, and the horizon emerge as altitude drops, followed by recognizable terrain the player can fly over. The camera moves continuously along the flight path. The horizon rotates gradually toward local up, including on routes that cross a pole. Clouds can mask transitions between distant and near terrain while players continue to steer or climb away.

At ground-level eye height, keep holding to walk along the terrain. On foot, drag up and hold to lift off from the current position. Flight and walking share the camera's position and heading. Turning at low altitude, climbing away before touchdown, and landing again at the same spot are normal maneuvers.

Verify that position and heading stay continuous across the atmosphere and surface under a single touch gesture. [Terrain and Rendering](terrain-rendering.md)

## Procedural Generation

- **Universe and planets.** The world seed determines star systems, orbits, and celestial features. Each planet has its own seed for terrain, surface materials, climate, and habitats. Large landforms seen from orbit should match what players find when they fly there. Generate nearby detail on demand and use coarser representations at a distance. Flight and walking share the same terrain.
- **Species.** Habitat and seed determine distinctive silhouettes, sizes, colors, movement, and behavior. Combine original forms and animations to generate individuals. Terrain, climate, and resources influence where species appear, giving players visible clues about where to look.
- **Communities.** Habitat rules generate sessile and mobile organisms that coexist and interact. Local time, wind, mist, and hot springs affect activity. The first two testable rules pair amber fans with sailwings and hot-spring colonies with tripod grazers. Different seeds can yield different species, habitats, and distributions from the same rule.
- **Revisiting.** The same seed and generation version produce stable terrain, species, and site identities regardless of generation order or approach direction. Familiar places remain recognizable while activity changes over time. Saves track the seed, generation version, player position, and discoveries. Persist only the player changes and event progress needed to resume.

## Event Scripts

Scripts set the timing of events. Each event has **trigger conditions, stages, effects, and exit conditions**. Triggers can depend on altitude, weather, line of sight, speed, community state, or previous discoveries. Scripts reference generated habitat features and sites.

For example, on a low flight into a canyon with sheltered terraces, windblown dust clears, a flock banks, and fans unfold beside the riverbed. The flock moves toward the generated site. Players can follow it or keep flying on their own route. Scripts can time group animation, weather, and sound. Events end naturally when the player leaves the area, climbs away, or misses the window. Event rules determine whether a revisit triggers the event again or shows the recorded outcome. Players retain control of the camera and flight throughout.

## First Acceptance Pass

1. Use at least two planets generated from different seeds in a test system to verify a complete free-flight route. Take off from the first, change course in space, and land at a suitable location on the second.
2. Approach the same planet from different headings and land in at least two separated surface areas. Walk away from the landing site, take off from a different spot, and return to the original site. Check control and visual continuity through reversals, aborted landings, and area transitions.
3. Check that two seeds produce different terrain, species, and communities. Revisit sites after loading the same seed in a different order and verify that locations and species match. Confirm that time and weather produce visible differences in behavior.
4. Verify that an event script can trigger at different generated sites. Follow, bypass, and leave each event midway to make sure exploration can continue in all three cases.
5. Measure frame times and touch response on the Waveshare AMOLED 1.75C in orbit, through the atmosphere, in low flight, and near a community. Record the longest stalls during transitions and landings or takeoffs. Use measurements to set viewing distances for terrain and wildlife.
6. On the device, look down at the terrain, drag up to take off, and land in another type of terrain. Check continuity of eye height and heading in the first frame after switching from flight to walking.
7. Use at least two generated star systems to verify leaving the starting region, crossing sectors, slowing down en route, and returning. Use the initial test region to verify that interstellar and surface coordinate systems work together.
