# FlightSim v4 — Ndless C port

Native C flight simulator for the TI-Nspire CX II with Ndless, based on `flightsim_v4.lua`.

## What is included

- Five selectable aircraft including Sport Prop, F/A-18 Blue Angels, X-43A, Quasar, and SR-72 Darkstar
- Aircraft-specific thrust, lift and drag, altitude-dependent air density, stalls, landings and fuel
- A spherical Earth textured with the supplied July 2004 Earth image, with eight texture levels and a curved horizon
- A global Landmarks gallery with the 31 explicitly listed cities, 80 m/px imagery, and 1,000 simplified buildings per city
- Airborne spawning at any latitude and longitude, including the poles, and a training runway in California
- A sky and atmosphere that follow the planet's true horizon, which curves more as you climb and becomes a full round limb from orbit
- About 48,000 airports with their real runways, plus small, medium and large airport buildings, and route planning on a helper globe you can rotate and zoom
- Day and night with a scattering-based sky, sun, ground lighting, stars and distance haze (see below)
- Procedural clouds on MED, HIGH and ULTRA
- Runways, a chase camera, spinning propeller and tapered jet plumes with glowing afterburner shock diamonds
- Heading tape, attitude indicator, throttle/fuel display, speed, Mach, altitude and vertical-speed HUD
- Arrow controls, optional joystick-style touchpad controls, and independent free-look camera control

Rendering uses the Ndless LCD blit API and a 320 × 240 RGB565 framebuffer. The globe uses a 6,371 km sphere as its ground surface. The supplied color image places coastlines and terrain colors, with surface elevation represented at sea level. Water detection uses the image colors. The renderer clips to the visible surface, selects a texture level by projected size and by distance from the camera (full quality within 25 km, then one level coarser each time the distance doubles, for every part of the globe; tune `EARTH_LOD_NEAR` and `EARTH_LOD_STEP` in `earth.h`), and keeps a cache of 256 decoded 64 × 64 tiles (about 1 MB; lower `CACHE_TILES` in `earth.c` if memory is tight) plus the two coarsest levels permanently in memory. The original 21,600 × 10,800 image resolution is available at the finest level. The game reads the tile index at launch and fetches individual tiles from the map file as needed.

## Controls

| Key | Action |
|---|---|
| Up / Down | Pitch nose up / down |
| Left / Right | Bank in flight; steer on the ground |
| `M` | Toggle touchpad joystick control in flight |
| `F` | Toggle free look; move a finger across the touchpad to look around without steering the aircraft |
| `+` or `=` / `-` | Increase / decrease throttle |
| `C` | Toggle altitude hold at the current altitude in flight |
| Hold `B` | Apply the wheel brakes on the ground |
| `I` | Invert pitch controls |
| `P` | Switch aircraft and reset flight |
| `V` | Change camera distance |
| `G` | Cycle texture quality: LOW / MED / HIGH / ULTRA |
| `L` | Choose an airborne spawn by latitude, longitude, and altitude |
| `H` | Return to the training runway |
| Enter | Pause / resume |
| `R` | Reset to the last selected spawn |
| Esc | Open the menu (the simulation pauses) |
| Ctrl+W | Exit the native simulator |

Hold the arrow keys to keep pitching or rolling. Airborne attitude supports full loops and rolls. In touchpad joystick mode (`M`), move your finger up or down from the center to pitch and left or right to roll (or steer during a ground roll). Holding your finger off-center keeps the input active. Slide back to the center for neutral. Free look (`F`) uses touchpad movement as relative camera motion instead: drag to pan and tilt the chase-camera view; the aircraft keeps responding to the arrow controls. Press `F` again to return to the normal follow camera. `I` reverses vertical flight input, and menus still use arrow presses.

The HUD shows the altitude-hold target. Manual pitch or touchdown disengages the hold. Roll and throttle remain under your control. After landing, reduce throttle and hold `B` to slow down. Release `B` to let the wheels roll again.

Quasar launches at 120 km from the default spawn. It has infinite fuel and reaches Mach 3771 at full throttle. At its highest speeds, the aircraft's pitch rate limits altitude hold as it follows the globe.

The SR-72 Darkstar takes off from runways and reaches Mach 10 in its cruise band around 50,000 m. It carries three hours of fuel at full throttle. A spawn at cruise altitude starts at a higher airspeed for the thinner air. Its low-poly mesh and face colors are derived from the supplied OBJ and base-color texture.

## Menus

The program opens on the main menu. Use Up/Down to select and Enter to choose. Esc during flight returns here, and Esc on the main menu resumes flight.

- **Play** starts or resumes the flight. After planning a route it starts you on the origin airport's longest runway.
- **Plan Route** opens the route planner (below).
- **Graphics** opens the settings below. Use Left/Right or Enter to change a value. Highlight **Time of Day** and press Enter to open its submenu. Esc goes back.
- **Exit** quits.

| Setting | Values | What it does |
|---|---|---|
| Quality | LOW / MED / HIGH / ULTRA | Texture detail, described below. `G` still cycles it in flight. |
| Anti Aliasing | 1x / 2x / 4x | 1x is off. 2x and 4x run FXAA on the 3D view and skip blocks whose luminance range is below the edge threshold. 2x searches 4 pixels along each edge, 4x searches 12 and reacts to lower contrast, so it is smoother and slower. |
| Frameskip | On / Off | On skips drawn frames when rendering is slow, running extra simulation steps (up to 6 per drawn frame) so flight stays in real time. Off draws every frame, so a slow renderer slows the simulation. Shows N/A if the calculator's timer is unavailable. |
| Render Resolution | 320x240 / 160x120 | At 160x120 the 3D view is drawn at half size and stretched 2x. The HUD stays full size. |
| Atmospheric Haze | On / Off | On fades distant terrain into the color of the sky at the horizon, the way real air does. Off leaves distant terrain unfaded. The sky, sun and day/night lighting are unaffected. |
| Dithering | On / Off | Uses an ordered pixel pattern to smooth color bands in the sky, sunlight glow, and terrain haze. |
| Time of Day | Local solar time in 24-hour format | Opens a submenu to set the hour, minute, and day cycle. |

In **Time of Day**, use Up/Down to select **Hour**, **Minute**, or **24h Cycle**, then use Left/Right to edit. Highlight **Apply** and press Enter to save. Press Esc to return to Graphics and discard edits.

Defaults are MED, 1x, Frameskip On, 320x240, Haze On, Dithering Off, and 12:00 with the day cycle off.

## Landmarks

Place `landmarks.tns` beside `flightsim.tns` and `earth_tiles.tns`. Open **Landmarks** from the main menu. Use the arrow keys to select a region in the two-column gallery and press Enter to start a flight 1,000 m above the center of that region. Esc returns to the main menu.

The pack contains every city named in the requested list (31 entries; the list contains one more city than the stated total of 30), with a 512 × 512 ground image per city at 80 m/pixel, a rendered preview, and exactly 1,000 simplified buildings (31,000 total). Each square covers about 41 km on a side. The textures are mipmapped and tiled. The game loads one city's building and tile index at a time and culls 2 km building cells outside the view. It draws up to 48 nearby buildings at full resolution and 24 on LOW or at 160 × 120.

To rebuild the pack, install Pillow, NumPy, Overture Maps, and Shapely for Python (`python -m pip install pillow numpy overturemaps shapely`), and put `curl` on your path. The command caches global imagery separately from older US-only imagery and reuses downloaded source data on later builds. Use the same `earth_tiles.tns` that you plan to transfer to the calculator so the edges match. The file must exist before building; pass its full path if it is stored elsewhere.

```sh
python make_landmarks.py "C:\path\to\earth_tiles.tns" landmarks.tns --fetch-imagery --fetch-buildings

Or, if `earth_tiles.tns` is in the current directory:

```sh
python make_landmarks.py earth_tiles.tns landmarks.tns --fetch-imagery --fetch-buildings
```
```

The city ground images are exported from Esri World Imagery, a global satellite/aerial basemap whose imagery sources include Esri, Maxar, Earthstar Geographics, and the GIS User Community. Retain the applicable source attribution when redistributing rendered material, and review the service terms for your use. The building footprints derive from the Overture Maps Foundation's global Buildings theme and include OpenStreetMap contributors and other upstream sources. The script selects 1,000 valid footprints for each city, simplifies their polygons, and uses source heights where available; other heights are estimated from floor count or footprint area. The derived building data is available under the Open Database License. [Esri World Imagery](https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9) · [Overture Buildings guide](https://docs.overturemaps.org/guides/buildings/) · [Overture attribution](https://docs.overturemaps.org/attribution/) · [Open Database License](https://opendatacommons.org/licenses/odbl/1-0/)

## Airports and routes

Airports come from OurAirports data. `make_airports.py` strips `airports.csv` and `runways.csv` down to real airports (small, medium and large only: no heliports, seaplane bases, balloonports or closed fields) and only the useful columns, and builds the `airports.tns` pack the game loads:

```sh
python make_airports.py airports.csv runways.csv
```

This writes `airports_slim.csv`, `runways_slim.csv` and `airports.tns` next to the inputs (or into `--out-dir`; `--slim-only` skips the pack). Transfer `airports.tns` into the same folder as `flightsim.tns` and `earth_tiles.tns`. The pack is about 4 MB and is read into memory at startup. It is optional: without it the game runs as before and Plan Route says the file is missing. Check the data's license before redistributing it. Elevation is kept in the slim CSV but ignored by the game, which puts every airport on the ground for now.

Runway ends come from the data when both are listed. Otherwise the runway is placed through the airport's reference point along its heading (or the heading implied by its number) with its listed length. Up to the four longest runways are used per airport, and airports with no usable runway data get a short strip.

**In flight** nearby airports are drawn from the data: runways with edge lines, centerline, threshold bars and (at night) edge lights, plus buildings by size. A small airport has a hangar or two, a medium one adds an apron, terminal, tower and hangars, and a large one has a big terminal with piers, a tall tower and cargo sheds. Buildings appear within a few kilometers and runways from farther away. The airport at the built-in spawn runway is not duplicated.

**Plan Route** shows the planet from above with north up. Left/Right/Up/Down turn it, `+` and `-` zoom, and the crosshair in the middle picks the airport under it (its name is shown at the top). Zooming out shows only large airports (yellow); medium ones (blue) appear as you zoom in, and small ones (white) when close. Enter picks the origin (green), then the destination (red), with a great-circle line and the distance in kilometers in the panel; Enter again starts over, and Del clears both. Esc returns to the main menu.

While a route is set, flight shows a marker on the destination, or an arrow at the edge of the screen pointing toward it, with its code and the distance in kilometers.

## Atmosphere and day/night

`atmosphere.c` holds a small single-scattering model that is built into tables when the program starts. Sunlight loses blue first on its way through air, so a low sun is orange and red. That one idea drives the color of the sun, the sky near the horizon (blue by day, orange then red toward a setting sun, pink opposite it), the light on the ground and the haze. Terrain, clouds, the runway and the aircraft darken and warm toward dusk and cool to blue at night, stars appear in a dark sky, and from orbit the day/night line (terminator) and the limb glow follow the sun. Haze thins with altitude, so it is strong looking along the ground and almost absent looking straight down from high up.

With **24h Cycle** on, the sun completes one circuit in 24 hours of simulation time. Opening the menu or pausing flight stops the clock. With the cycle off, each spawn starts at the selected local solar time. Flying east or west changes local solar time in either mode.

The atmosphere approximates scattering, with brightness tuned visually. Constants such as `HAZE_LENGTH` and `GROUND_FLOOR` are at the top of `atmosphere.c`.

The terrain renderer reuses projected corners as patches split and computes screen row and column ray terms once where they are needed. It caches ray lengths across frames for the same viewport and field of view. Haze has its own adaptive interpolation grid and blends over the finished terrain. It refines where opacity or tint changes quickly, including near the horizon.

Graphics quality controls texture detail only. The surface is drawn out to 10,000 km on every setting (`EARTH_DRAW_DISTANCE` in `earth.h`). Each setting shifts every tile by a fixed number of levels from what the renderer would otherwise pick:

| Setting | Tile level | Clouds |
|---|---|---|
| LOW | 1 level coarser | off |
| MED (default) | unchanged | on |
| HIGH | 1 level finer | on |
| ULTRA | 2 levels finer | on |

Finer settings never use a level with more than one texel per pixel (`EARTH_MAX_TEXELS_PER_PIXEL` in `earth.h`), since extra detail past that cannot be seen and only costs time. MED is unaffected by the cap.

The Earth texture is brightened when the map is loaded; adjust `EARTH_GAMMA` (below 1 brightens, 1 turns it off) and `EARTH_GAIN` in `earth.h`. In the spawn editor, press Tab or Up/Down to select a field. Enter signed decimal coordinates, with west and south negative, and an altitude in meters from 50 to 500,000. Press Enter to spawn or Esc to cancel.

## Build locally

In the Windows workspace, run `Build-FlightSim.cmd` to build with the installed Ndless SDK.

Install the official Ndless SDK and make sure `nspire-gcc`, `nspire-ld`, `genzehn`, `make-prg`, `nspire-tools`, and `make` are on `PATH`.

The toolchain and helper libraries must be built once for that SDK checkout. From the Ndless repository root:

```sh
cd ndless-sdk/toolchain
./build_toolchain.sh
cd ..
make build-libsyscalls build-libndls
make -C thirdparty nspireio
make -C tools/genzehn
```

The `nspireio` target supplies `libnspireio.a`, including the HUD bitmap font.
The project Makefile builds this library on demand if it is missing and the
SDK's `nspire-io` submodule is present.

Then build this project with the SDK tools on `PATH`:

```sh
make clean all
```

The result is `flightsim.tns`. The ELF intermediate is `flightsim.elf`. The build uses the Ndless SDK's bundled zlib for tile decoding.

You can override the SDK path if automatic discovery through `nspire-tools path` is unavailable:

```sh
make NDLESS_SDK=/path/to/Ndless/ndless-sdk
```

## GitHub Actions

`.github/workflows/build.yml` uses separate restore/build/save stages. Each cache is saved immediately after its matching build completes successfully, rather than waiting for the entire job to finish. This means a later failure (for example, while linking FlightSim) does not discard earlier SDK build results.

The workflow independently caches:

- The ARM cross-toolchain installation and downloaded toolchain sources
- `libsyscalls` (including its generated syscall declaration header)
- `libndls`
- `libnspireio`
- The host-side `genzehn` packager
- Both Zehn loaders and the zlib build products they depend on
- A CI patch adds the SDK `thirdparty/zlib` directory to the compressed loader include path, fixing its missing `zlib.h` header lookup
- The compiled FlightSim objects, ELF, and calculator program, keyed to the C sources, header, and Makefile

On a cache hit, the corresponding build step is skipped. An unchanged FlightSim source/build configuration can therefore skip compilation and packaging altogether. Ubuntu package installation and the SDK checkout still run on each hosted runner because GitHub Actions jobs start on fresh virtual machines. The `.tns` and `.elf` files are uploaded as the `flightsim-ndless` workflow artifact.

## Run

Extract the calculator ZIP and transfer `flightsim.tns`, `earth_tiles.tns`, and `landmarks.tns` into the same folder on the calculator. Include `airports.tns` for airports and route planning. Open `flightsim.tns` with a compatible Ndless installation active. Total storage depends on the selected Earth texture levels and the generated Landmarks pack; check the sizes of the `.tns` files before transferring them.

To regenerate the map, install Pillow for Python and use the original 2:1 image. Generate it alongside the built calculator program.

```sh
python make_earth_tiles.py world.200407.3x21600x10800.jpg earth_tiles.tns
```

### Stripping texture levels

The tile pack holds eight levels (21,600, 10,800, 5,400, 2,700, 1,350, 675, 338 and 169 pixels wide). Any of them can be left out to save space:

```sh
python make_earth_tiles.py world.jpg earth_tiles.tns --list-levels
python make_earth_tiles.py world.jpg earth_tiles.tns --strip 0            # drop the 21k level
python make_earth_tiles.py world.jpg earth_tiles.tns --strip 21600,10800  # by level number or width
python make_earth_tiles.py world.jpg earth_tiles.tns --keep 2,3,4,5,6,7   # or say what to keep
python make_earth_tiles.py world.jpg earth_tiles.tns -i                   # pick from a menu
```

At least one level must remain. When the renderer wants a level that is not in the pack it uses the next coarser stored level, or the nearest finer one if none is coarser. Packs made before this change still load. The new packs use the `FSEARTH2` format, so rebuild `flightsim.tns` and `earth_tiles.tns` together.

Check the Ndless project's OS compatibility notes before changing calculator OS versions. The official project currently labels its r2023 release for TI-Nspire OS versions up to 6.4.0.74, with CX II installation instructions specifically listing OS 6.2.0.333 and 6.4.0.74.

## Port notes

Each 30 ms flight step tracks the aircraft's orientation and velocity independently in globe coordinates. Angle of attack sets lift and stall behavior, banked lift turns the aircraft, and drag opposes the flight path. Engine response, air density and the speed of sound vary by aircraft or altitude. The solver uses a tabulated atmosphere and single-precision forces. Landings check the path of each step against the globe's sea-level surface.
