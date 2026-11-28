# S-LX guidance profile (UKROC 2027 competition)

This is the per-rocket **flight** profile for the FC6-II avionics tree. It is
compiled only when selected with `ROCKET=s-lx`; no upstream file is deleted and
no existing target changes behaviour. The ESP32-C3 Rust flight stack in the
main rocket project is untouched.

Simulation tooling now lives in the sibling **`../FC6-II-simulator/`** repo:
CFD, physics, the Rust X11 visualiser, the 100 Hz trajectory surrogate and the
fin-plate CAD generator. The Verilator HIL bench was removed — the profile SDK
(`../../sdk/`) runs the real C guidance core in-process instead.

## What is here

| Path | Purpose |
|---|---|
| `profile.mk` | include/vpath glue consumed by `src/Makefile.defs` |
| `include/slx_profile.h` | flight constants, states, CSV schema, explicit no-radio/GPS/pyro rails |
| `include/slx_aero.h` | aerodynamic lookup/FFI declarations used by the SDK |
| `src/slx_profile.c` | hardware-independent 100 Hz control law |
| `src/slx_aero.c` | fin-state lookup, moment and drag model (compiled by gcc, never edited for the SDK) |
| `include/slx_stm32_pinmap.h` | STM32F103C8T6 Blue Pill pin map |
| `tests/test_slx_*.c` | host tests for constants, interpolation, mixer, state machine, accel gate, coast weathervane, failsafe |
| `model.yaml` | systems-engineering manifest (dimensions, motor, target, aero inputs) |
| `data/` | text-only profile manifest + eight CFD-derived fin states consumed by `../../sdk/` |

The flight target lives at `src/s-lx-bluepill-f103/` and is appended to
`ARMM3DIRS` only for this rocket. It uses three new shared drivers
(`ao_bmp280`, `ao_icm20689`, `ao_pca9685`), all additive.

## Flight profile

| Item | Value |
|---|---|
| Motor | AeroTech F32, 24 mm, single-use, 56.9 Ns, 4 s delay |
| Target apogee | 229 m / 750 ft, ±5 m in local CI |
| Duration window | 34–37 s |
| Loop | 100 Hz, `DT = 0.01 s` |
| Launch detect | arm closed and `|a| > 2.0 g` |
| Rail hold | 300 ms, fins neutral |
| Boost schedule | 0° before 0.30 s; 1.9° until 2.20 s; 0° afterwards |
| Attitude filter | gyro integration with 3% accel correction, only when `az > 0.5 g` |
| Trim gains | `K_ALT = 0.010`, `K_VEL = 0.080`, `K_APOGEE = 0.200` |
| Apogee estimator | `APOGEE_DRAG_G = 1.55` |
| Trim clamp | 0–4° (can only reduce apogee) |
| Coast weathervane | after 2.0 s, centre fins if estimated body tilt > 3° |
| Servo clamp | ±15°, 1500 µs centre, 40 µs/deg |
| Descent | fins neutral at baro peak − 3 m |
| Fault | ten bad sensor reads or any init failure centres all fins |

CSV header (same as the flight stack):

```
t_ms,state,p_pa,alt_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg,fin0,fin1,fin2,fin3,vbat_v,vv_ms,pred_apo_m,ref_alt_m,ref_vv_ms,tilt_cmd_deg
```

## Rule 13 posture

No radio receiver/transmitter, no GNSS dependency, no ground-command parser
and no pyro output. Recovery is performed only by the F32 motor's own ejection
charge. The IMU/barometer breakouts and MCU module are commercial parts, while
the assembled controller is specific to this rocket.

## Build and verify

```sh
make -C rockets/s-lx ci                         # host C tests + model manifest
make -C sdk test                                # gcc C tests + cargo SDK tests
make -C sdk solve OUT=build/trajectory.csv      # fin angle hitting 229 m
make -C sdk simulate                            # closed-loop C-core run + telemetry
make -C ../FC6-II-simulator ci                  # surrogate 16-mode regression
```

The SDK also creates new profiles from an STL mesh plus a movable-surface
description; see `../../sdk/README.md`.

The GNU Make pipeline uses tools available on a standard FHS Linux system
(`cc`, `python3`, `cargo`). A parallel Nix pipeline is available from the
repository root:

```sh
nix develop             # FHS-equivalent toolchain without changing the Makefile
nix run .#slx-sdk-test  # gcc C core + Rust SDK tests
nix run .#slx-sdk-solve # fin angle that hits 229 m
```

## Known open items

* Verify physical fin numbering: `xmix_p15` couples pitch and yaw.
* Canopy `Cd ≈ 0.865` / `CdA = 0.150` needs a ground drop/ejection test.
* Flutter check and ground-test the real ICM-20689/BMP280/PCA9685 + SD + servo
  timing on the flight PCB.
* True moving-boundary CFD is handled in the sibling `FC6-II-simulator` repo.
