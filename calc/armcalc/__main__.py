"""python -m armcalc [--arm config/arm.toml] [--catalog config/catalog.toml] [--out docs/generated]

Exit code 0 when every check passes, 1 otherwise (usable as a CI gate).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .model import ArmModel, load
from .report import render, to_json

ROOT = Path(__file__).resolve().parents[2]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="armcalc")
    p.add_argument("--arm", type=Path, default=ROOT / "config" / "arm.toml")
    p.add_argument("--catalog", type=Path, default=ROOT / "config" / "catalog.toml")
    p.add_argument("--out", type=Path, default=ROOT / "docs" / "generated")
    a = p.parse_args(argv)
    model = ArmModel(load(a.arm), load(a.catalog))
    md, data = render(model)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "joint_sizing.md").write_text(md, encoding="utf-8")
    (a.out / "joint_sizing.json").write_text(to_json(data), encoding="utf-8")
    s = data["summary"]
    for j, r in s["reqs"].items():
        print(f"{j}: grav {r['gravity']:6.2f} Nm | cont {r['avail_cont']:6.1f}/{r['req_cont']:6.1f} "
              f"| peak {r['avail_peak']:6.1f}/{r['req_peak']:6.1f} | speed {r['avail_speed']:5.0f}/{r['req_speed']:4.0f} "
              f"| {'ok' if r['ok'] else 'FAIL ' + str([k for k, v in r['checks'].items() if not v])}")
    print("checks:", s["checks"])
    print(f"static flange deflection {s['defl']['static_total']*1000:.2f} mm, "
          f"lost motion {s['defl']['lost_total']*1000:.2f} mm")
    print(f"report -> {a.out / 'joint_sizing.md'}")
    return 0 if s["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
