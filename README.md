# FlightSim v4 — Ndless C port

Native C conversion of `flightsim_v4.lua` for the TI-Nspire CX II with Ndless.

## What is included

- Three selectable aircraft: Sport Prop, F/A-18 Blue Angels, and X-43A
- Flight dynamics: thrust, drag, altitude-dependent speed, stall, turning, landing, fuel and crash detection
- Procedural terrain with multiple levels of detail
- Deterministic buildings, trees and high-quality clouds
- Runway, chase camera, aircraft meshes, propeller, exhaust and afterburner effects
- Heading tape, attitude indicator, throttle/fuel display, speed, Mach, altitude and vertical-speed HUD
- Keyboard controls matching the Lua version

Rendering uses Ndless's nGC graphic-context API. Input is polled through `isKeyPressed()` in a native game loop. Terrain heights and procedural scenery cells are cached to reduce repeat calculations on the calculator.

## Controls

| Key | Action |
|---|---|
| Up / Down | Pitch nose up / down |
| Left / Right | Bank in flight; steer on the ground |
| `+` / `-` | Increase / decrease throttle |
| `C` | Level wings and nose |
| `I` | Invert pitch controls |
| `P` | Switch aircraft and reset flight |
| `V` | Change camera distance |
| `G` | Cycle HIGH / MED / LOW graphics |
| Enter | Pause / resume |
| `R` or Esc | Reset flight |

## Build locally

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

The `nspireio` target matters even though the game does not directly use the
Nspire I/O API: the Ndless compiler's default link specs reference
`libnspireio.a`. The project Makefile also builds this library on demand if it
is missing and the SDK's `nspire-io` submodule is present.

Then build this project with the SDK tools on `PATH`:

```sh
make clean all
```

The result is `flightsim.tns`. The ELF intermediate is `flightsim.elf`.

You can override the SDK path if automatic discovery through `nspire-tools path` is unavailable:

```sh
make NDLESS_SDK=/path/to/Ndless/ndless-sdk
```

## GitHub Actions

`.github/workflows/build.yml` checks out the official Ndless repository and its submodules, restores the cached ARM toolchain when available (building it on a cache miss), builds the Ndless support libraries and the required `nspireio` static library, builds `genzehn`, then runs `make clean all`. The official `make-prg` helper builds its small loader the first time it is invoked. The `.tns` and `.elf` files are uploaded as the `flightsim-ndless` workflow artifact.

## Run

Transfer `flightsim.tns` to the calculator and open it while a compatible Ndless installation is active. The program is a native executable; it is not a Lua document.

Check the Ndless project's OS compatibility notes before changing calculator OS versions. The official project currently labels its r2023 release for TI-Nspire OS versions up to 6.4.0.74, with CX II installation instructions specifically listing OS 6.2.0.333 and 6.4.0.74.

## Port notes

This is a native rewrite, not an embedded Lua interpreter. The aircraft definitions, core flight model, procedural scenery rules, camera transforms and HUD behavior have been carried over into C. Some implementation details differ because the Ndless nGC API has different drawing and input interfaces. Rendering speed and visual behavior still need a test run on actual CX II hardware; no physical-calculator run has been performed as part of this build.
