# Rocket profiles

This directory holds **per-rocket flight profiles** compiled into the upstream
FC6-II firmware. It is additive: upstream targets and their build behaviour are
unchanged unless a profile is selected. Simulation tooling is in the sibling
`../FC6-II-simulator/` repo; this tree keeps flight code, compact text data and
the systems-engineering manifest.

## Selecting a profile

```sh
make -C src ROCKET=s-lx                     # build full tree with the profile available
make -C src/s-lx-bluepill-f103 ROCKET=s-lx  # build only the S-LX flight target
make -C rockets/s-lx ci                     # host C tests + manifest check
make -C sdk test                            # gcc C core + Rust SDK tests
make -C sdk simulate                        # closed-loop C-core run
make -C ../FC6-II-simulator ci              # 100 Hz surrogate regression
```

`src/Makefile.defs` includes `rockets/<ROCKET>/profile.mk` only when `ROCKET`
is set. That file contributes the profile's include path and source vpath; it
cannot remove or override any upstream source. `src/Makefile` appends the
profile's flight target to `ARMM3DIRS` only for the matching rocket.

## Creating a profile

`sdk/` is the standalone profile tool. It creates a new rocket's full profile
directory from a mesh plus a movable-surface description, writes this repo's
text data, generates the CFD config in `../FC6-II-simulator/`, runs that repo's
`make cfd-record`, and imports the fitted lookup into `data/aero.csv`.

```sh
make -C sdk create CREATE_NAME=<name> STL=<model.stl> SURFACES=<surfaces.json>

# Or derive geometry, surfaces and motor metadata from an OpenRocket design
# using the SDK's Rust .ork converter:
make -C sdk create CREATE_NAME=<name> ORK=<design.ork> MOVABLE_FINS=auto
```

`create` runs from this FC6-II root, so input paths are relative to it
(absolute paths also work). `MOVABLE_FINS=none` keeps all fins fixed
(neutral-only aero table, no CFD sweep); `all` moves every fin set;
names/indices select a subset. The SDK wrapper drives the simulator's GPU
CFD sweep automatically; pass `CREATE_FLAGS=--no-cfd` when Taichi/CUDA is
unavailable.

Keep the guidance core free of radio, GNSS, pyro and ground-command code.
Rule 13 compliance is a per-profile property documented in the profile README.

## Verification contract

`make -C rockets/<name> ci` runs host C tests of the guidance constants,
state machine and mixer, plus the manifest/asset check. The 100 Hz surrogate
and its 16-mode regression live in `../FC6-II-simulator/`; the SDK's
`simulate` command runs the same C core in-process and writes telemetry and
event logs. There is no GitHub Actions workflow — verification is local.
Hardware timing tests remain mandatory before flight.
