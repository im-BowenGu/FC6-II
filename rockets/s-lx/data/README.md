# S-LX avionics profile data

Only text data lives here. The profile SDK in `../../sdk/` consumes these two
files to predict fin effects and solve for a target trajectory.

| File | Content |
|---|---|
| `profile.json` | motor thrust table, mass, area, target, guidance rails, fitted aero coefficients |
| `aero.csv` | eight CFD-derived fin states: fin angles, moments (Ty/Tz/Tx) and drag increment |

Provenance: the fin states and the `cd0`/`kd`/`linear` coefficients come from the
Taichi/CUDA sweep and its frozen lookup. `effective_cd0` is calibrated so the
SDK's reduced-order model reproduces the committed OpenRocket F32 reference
apogee (239.56 m); it is not the CFD fin coefficient. The sweep used the earlier
100 mm / 74×50 mm fin planform; the rocket design now uses area-preserving
95 mm / 78×53 mm fins (same area and mass). Re-run the GPU sweep before updating
these coefficients for the new planform.

Rocket STLs, OpenRocket models, meshes and the full CFD solver are deliberately
**not** in this repo. They stay in the separate rocket working tree outside
FC6-II; only these fitted numbers are versioned with the avionics.

Regenerate `aero.csv` from the recorded sweep outside this repo, then commit
only the resulting numeric table here.
