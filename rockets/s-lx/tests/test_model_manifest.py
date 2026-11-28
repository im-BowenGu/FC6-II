#!/usr/bin/env python3
"""Check that model.yaml stays consistent with the profile and its assets.

No third-party YAML parser is used: this is a small guard against a manifest
silently drifting away from the compiled constants or losing a referenced
model/CFD input.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent.parent.parent
SIMULATOR = WORKSPACE / "FC6-II-simulator"
ROCKET = WORKSPACE / "rocket"


def main() -> int:
    manifest = (ROOT / "model.yaml").read_text()
    header = (ROOT / "include" / "slx_profile.h").read_text()
    errors: list[str] = []

    def require(text: str, token: str, where: str) -> None:
        if token not in text:
            errors.append(f"{where}: missing {token!r}")

    for token in ("apogee_m: 229.0", "apogee_tolerance_m: 5.0",
                  "duration_min_s: 34.0", "duration_max_s: 37.0",
                  "337c2384aa7c96644eed28153bd00ac8"):
        require(manifest, token, "model.yaml")

    match = re.search(r"#define\s+SLX_TARGET_APOGEE_M\s+([0-9.]+)f", header)
    if not match or float(match.group(1)) != 229.0:
        errors.append("slx_profile.h: SLX_TARGET_APOGEE_M must be 229.0f")

    # The simulator owns CFD, CAD geometry and the 100 Hz surrogate.
    sim_assets = (
        "rockets/s-lx/sim/run_dynamic_sim.py",
        "rockets/s-lx/sim/data/reference_flight.csv",
        "rockets/s-lx/sim/data/cfd/fluidx3d/configs/manifest.json",
        "rockets/s-lx/sim/data/cfd/fluidx3d/logs/neutral_force.csv",
        "rockets/s-lx/sim/data/cfd/fluidx3d/logs/xmix_p15_force.csv",
        "rockets/s-lx/cfd/fin_states.yaml",
        "rockets/s-lx/config/cfd.json",
        "rockets/s-lx/config/physics.json",
        "rockets/s-lx/config/vis.json",
        "rockets/s-lx/cad/generate_fin_plate_stl.py",
    )
    for asset in sim_assets:
        if not (SIMULATOR / asset).is_file():
            errors.append(f"missing simulator asset: {asset}")

    # OpenRocket designs live in the main rocket working tree.
    for name in ("S-LX.ork", "S-LX-ESP32C3.ork", "S-LX-STM32F103.ork"):
        if not (ROCKET / "s-lx" / "cad" / "models" / name).is_file():
            errors.append(f"missing rocket model: {name}")

    if errors:
        print("model.yaml check FAILED:\n  " + "\n  ".join(errors))
        return 1
    print("model.yaml check PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
