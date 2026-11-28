# FC6-II profile SDK

One repo, three rockets. This top-level tool owns the **whole profile
lifecycle**: create a complete profile from a mesh, fit its aerodynamic data
with a CFD sweep, tune it, verify it, and run the real flight C core closed
loop. It is deliberately separate from simulation tooling and from the deleted
HIL bench.

No STLs, OpenRocket projects, CFD meshes or flight simulators are versioned
here. Only compact text data lives in `rockets/<name>/data/`.

## What is here

| Path | Purpose |
|---|---|
| `src/lib.rs` | profile/aero loaders, reduced-order 100 Hz model |
| `src/ffi.rs` | Rust ↔ C structs and declarations for the untouched flight core |
| `src/json.rs` | dependency-free JSON reader and writer (no crates.io access) |
| `src/stl.rs` | binary/ASCII STL reader and binary writer/append helpers |
| `src/ork.rs` | dependency-free `.ork` (ZIP/DEFLATE/XML) → STL + manifest converter |
| `src/surfaces.rs` | movable-surface schema, attachment/axis/range, CFD states |
| `src/create.rs` | profile scaffold, simulator config, GPU CFD wrapper, lookup import |
| `src/simulate.rs` | closed-loop C-core simulation with actuator/plant/sensor frames |
| `src/main.rs` | `rocket-profile` CLI |
| `templates/` | starting points for profile data and surface descriptions |
| `tests/sdk.rs` | SDK checks against S-LX data and the new commands |

## Commands

```sh
make -C sdk test                              # gcc C tests + cargo Rust tests
make -C sdk validate                          # manifest, rails and aero table
make -C sdk predict FIN=0                     # neutral apogee (~239.56 m)
make -C sdk solve OUT=build/traj.csv          # fin angle that hits 229 m
make -C sdk simulate                          # closed-loop C core + telemetry
make -C sdk create CREATE_NAME=newrocket \
      STL=/path/to/rocket.stl \
      SURFACES=/path/to/surfaces.json

# From an OpenRocket design: geometry + movable fin selection are derived.
make -C sdk create CREATE_NAME=demork \
      ORK=../path/to/design.ork MOVABLE_FINS=auto
```

`create` runs from the FC6-II root, so `ORK=`, `STL=`, `SURFACES=` and
`SIMULATOR=` are interpreted relative to that root (absolute paths also work).

`simulate` writes `build/simulate.csv` (the flight CSV schema) and
`build/simulate.events.jsonl` (state changes, apogee, ejection). Override with
`SIM_OUT`, `EVENTS` and `SIM_ARGS` (for example `SIM_ARGS="--tilt 5 --wind 3"`).

`create` needs a GPU/Taichi for the automatic CFD sweep. Rust drives it by
calling `make cfd-record` in the sibling simulator repo with the per-rocket
`CFD_CONFIG` and the shared Taichi recorder (`LIVE_CFD`). Without a GPU, run
`CREATE_FLAGS=--no-cfd` to keep the scaffold, then install Taichi and rerun
with `--force`. The command fails with the `make cfd-record` output if the
sweep cannot run; it never silently writes an unverified lookup.

## Creating a profile from `.ork`

`ORK=<design.ork>` (or `--ork <design.ork>`) uses this SDK's own Rust converter
(`src/ork.rs`, no Python and no crates) to read the design's ZIP/DEFLATE/XML
member and generate local STLs plus a compact `components.json` under
`FC6-II-simulator/rockets/<name>/cad/`. It emits a watertight `body.stl`, one
`fin_<set>_<copy>.stl` per fin copy, a combined `rocket.stl` for the visualiser,
and the manifest. The SDK reads that manifest to derive surfaces, body
dimensions and motor metadata, reads `body.stl` for the geometry block, and
points the CFD/visualiser config at `rocket.stl`. `.ork` and `.stl` files stay
local and unversioned; only the text manifest/profile is usable for version
control. `SURFACES=` still overrides the derived surfaces explicitly. The
simulator repo no longer carries a CAD/profile exporter.

`MOVABLE_FINS=` (or `--movable-fins`) selects which included fin sets move:

| Value | Meaning |
|---|---|
| `auto` (default) | first fin set with ≤4 copies; the rest stay fixed |
| `all` | every fin set (fails cleanly if more than 4 channels) |
| `none` | no movable fins; neutral-only aero table, no CFD sweep |
| `name,name,...` or index | explicit fin set names or 0-based indices |

Fixed fins are still written as STL geometry and remain in baseline drag; they
are excluded from the CFD sweep. At most four movable channels are supported.
`--ork` and `--stl` are mutually exclusive.

A surface description is JSON. `_m` and `_mm` suffixes are both accepted:

```json
{
  "surfaces": [
    {
      "name": "fin", "kind": "fin", "count": 4,
      "attachment_m": [0.80, 0.038, 0.0], "span_axis": [0, 1, 0],
      "deflection_range_deg": [-15, 15],
      "chord_m": 0.075, "span_m": 0.10, "thickness_m": 0.004,
      "movable": true
    }
  ]
}
```

See `templates/surfaces.json.in` and `templates/surfaces-canard.json.in`.
Up to four movable channels are swept: a four-fin X-mix, or e.g. two fins plus
two canards. Each group records its kind, count, first hinge attachment,
hinge/span axis, deflection range and plate dimensions, plus `movable`
(default `true` for backward compatibility). `create` derives sweep states
only from movable groups and writes the same metadata, including the `movable`
flag, into the simulator's `rockets/<name>/config/cfd.json` and
`cfd/fin_states.yaml`, so the CFD geometry moves the parts the user described
rather than anonymous fins.

The STL is a local input: its bounding box, volume and triangle count are
written into `data/profile.json` under `geometry`, but the mesh is never copied
or committed. Units default to millimetres (`--units m|cm|in` to override).

The generated C core is plain C99 compiled with **gcc**, parameterised from the
manifest and containing no radio/GPS/pyro code. The `.ork` route fills in motor
designation, digest, diameter and delay from the design, but thrust, propellant
and liftoff/empty mass must still be completed before using `predict`, `solve`
or `simulate` on a new profile.

## Why Rust/C interop

The upstream avionics C code is not modified. For S-LX, the SDK compiles
`rockets/s-lx/src/slx_aero.c` and `slx_profile.c` with **gcc** into
`build/libslx_c.a`, then Rust calls their stable hardware-independent functions
through `extern "C"`. For created rockets, their own generated C99 core is used.
LLVM is present for the Rust side only; clang is not used for C.

## Model limits

`predict`/`solve` are reduced-order sizing tools: vertical 1-DOF flight,
tabulated thrust, linear mass loss, C-derived fin moments/drag and a parachute
phase after `eject_s`. `simulate` adds the HIL plant essentials: 10 ms command
delay, 50 Hz servo latch, 300 °/s slew, 35 ms lag, 20 ms aero response, baro
and IMU frames, and the real `slx_guidance_tick` state machine. Neither replaces
ground testing of real sensors, servos and recovery hardware.
