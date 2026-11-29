# FC6-II profile SDK

Tools for creating and verifying rocket flight profiles. `create` builds a
profile from a mesh plus movable-surface description and drives a CFD sweep;
`validate`, `predict` and `solve` check and tune the aero table; `simulate`
runs the flight C guidance core closed loop. No STLs or crates.io dependencies
are versioned.

## Layout

| Path | Purpose |
| --- | --- |
| `src/lib.rs` | profile/aero loaders, reduced-order 100 Hz model |
| `src/ffi.rs` | C struct layouts and extern declarations |
| `src/json.rs` | dependency-free JSON reader/writer |
| `src/stl.rs` | STL reader/writer |
| `src/ork.rs` | `.ork` → STL + manifest converter |
| `src/surfaces.rs` | movable-surface schema |
| `src/create.rs` | profile creation, CFD wrapper, lookup import |
| `src/simulate.rs` | closed-loop C-core simulation |
| `src/main.rs` | `rocket-profile` CLI |
| `templates/` | starting-point JSON files |

## Usage

Run from the FC6-II root:

```sh
make -C sdk test                        # gcc C tests + cargo Rust tests
make -C sdk validate                    # check manifest and aero table
make -C sdk predict FIN=0               # neutral apogee
make -C sdk solve OUT=build/traj.csv    # fin angle for target apogee
make -C sdk simulate                    # closed-loop C core + telemetry CSV
```

Create a profile from an STL mesh:

```sh
make -C sdk create CREATE_NAME=newrocket \
      STL=/path/to/rocket.stl \
      SURFACES=/path/to/surfaces.json
```

Or from an OpenRocket design (geometry and movable fins are derived):

```sh
make -C sdk create CREATE_NAME=demork \
      ORK=../path/to/design.ork MOVABLE_FINS=auto
```

`create` interprets `ORK=`, `STL=`, `SURFACES=` and `SIMULATOR=` relative to the
FC6-II root. It runs `make cfd-record` in the sibling simulator repo to generate
the aero lookup; without a GPU, use `CREATE_FLAGS=--no-cfd` to keep the scaffold
and rerun with `--force` later. It never writes an unverified lookup.

`MOVABLE_FINS=` accepts `auto` (default, first fin set with ≤4 copies), `all`,
`none`, or a comma-separated list of fin set names/indices. At most four
movable channels are supported. `--ork` and `--stl` are mutually exclusive.

`simulate` writes `build/simulate.csv` (flight CSV schema) and
`build/simulate.events.jsonl`. Override with `SIM_OUT`, `EVENTS` and `SIM_ARGS`
(e.g. `SIM_ARGS="--tilt 5 --wind 3"`).

## Surface description

JSON with `_m` or `_mm` suffixes. See `templates/surfaces.json.in`.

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

`predict` and `solve` are reduced-order sizing tools (vertical 1-DOF, tabulated
thrust, parachute after `eject_s`); `simulate` adds command delay, servo slew and
sensor frames around the real guidance state machine. Neither replaces ground
testing.
