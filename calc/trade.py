"""Per-axis transmission trade study: harmonic vs planetary vs cycloidal.

    python trade.py            # writes docs/generated/transmission_trade.md

For every joint and every transmission technology, the best catalog option
(drive x stage) is found with the other five joints held at their arm.toml
selection. "System" re-runs the full model: every joint's torque/speed/brake
checks, flange deflection and the backlash lost-motion budget. Ranking inside a
technology: system pass first, then joint pass, then cost, then mass.
"""
from __future__ import annotations

import datetime as _dt
import itertools
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from armcalc.model import ArmModel, JOINTS, load  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]

TECH = [
    ("harmonic", lambda s: s.startswith("hd")),
    ("planetary (precision <=3')", lambda s: s == "pl42_10p"),
    ("planetary (low-backlash <=10')", lambda s: s in ("pl42_10m", "pl42_20m")),
    ("planetary (economy)", lambda s: s in ("pl42_10e", "pg17_19", "pg17_27", "pg17_51", "pg23_10", "pg23_20")),
    ("cycloidal (machined)", lambda s: s.startswith("cyc_m")),
    ("cycloidal (printed)", lambda s: s.startswith("cyc_print")),
]


def evaluate(base: ArmModel, joint: str, did: str, sid: str) -> dict:
    m = base.with_drive(joint, did, sid)
    r = m.joint_requirements(joint)
    S = m.summary()
    d = m.drives[joint]
    return dict(joint=joint, drive=did, stage=sid, r=r, sys_ok=S["ok"], checks=S["checks"],
                lost=S["defl"]["lost_total"] * 1000, lost_j=S["defl"]["lost_motion"][joint] * 1000,
                defl=S["defl"]["static_total"] * 1000, eff=d.stage["efficiency"],
                status=d.stage.get("status", "?"), printed=d.printed)


def best(base: ArmModel, joint: str, pred) -> dict | None:
    rows = []
    for (did, d), (sid, s) in itertools.product(base.cat["drive"].items(), base.cat["stage"].items()):
        if not pred(sid) or d["frame"] not in s["fits"]:
            continue
        rows.append(evaluate(base, joint, did, sid))
    if not rows:
        return None
    rows.sort(key=lambda x: (not x["sys_ok"], not x["r"]["ok"], x["r"]["price"], x["r"]["mass"]))
    return rows[0]


def why(x: dict) -> str:
    if x["sys_ok"]:
        return "passes"
    fails = [k for k, v in x["r"]["checks"].items() if not v]
    fails += [k.replace("_", " ") for k, v in x["checks"].items() if not v and k != "joints"]
    if not x["checks"]["joints"] and x["r"]["ok"]:
        fails.append("overloads other joints (added mass)")
    return "fails: " + ", ".join(dict.fromkeys(fails))


def main() -> int:
    base = ArmModel(load(ROOT / "config/arm.toml"), load(ROOT / "config/catalog.toml"))
    S0 = base.summary()
    L = ["# Transmission trade study (generated)\n",
         f"> Generated {_dt.date.today().isoformat()} by `python calc/trade.py` from `config/arm.toml` + "
         "`config/catalog.toml`. Do not edit by hand. Decision and qualitative criteria: "
         "`docs/07_transmission_trade.md`.\n",
         f"Baseline (arm.toml selection): lost motion **{S0['defl']['lost_total'] * 1000:.2f} mm** "
         f"(budget {base.arm['safety']['max_lost_motion_mm']:.1f}), static flange deflection "
         f"**{S0['defl']['static_total'] * 1000:.2f} mm** (limit {base.arm['safety']['max_flange_deflection_mm']:.1f}); "
         f"system {'PASS' if S0['ok'] else 'FAIL'}.\n",
         "Each row: the best option of that technology for the joint, with the other joints unchanged. "
         "*Lost motion* is the whole-arm total if this option were selected.\n"]
    for j in JOINTS:
        sel = base.arm["joints"][j]
        L += [f"## {j} — selected: `{sel['drive']}` + `{sel['stage']}`\n",
              "| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | "
              "Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for name, pred in TECH:
            x = best(base, j, pred)
            if x is None:
                continue
            r = x["r"]
            mark = " **(selected)**" if (x["drive"], x["stage"]) == (sel["drive"], sel["stage"]) else ""
            L.append(f"| {name} | `{x['drive']}` + `{x['stage']}`{mark} | {r['ratio']:.0f} | "
                     f"{r['avail_cont']:.1f} / {r['req_cont']:.1f} | {r['avail_peak']:.1f} / {r['req_peak']:.1f} | "
                     f"{r['avail_speed']:.0f} / {r['req_speed']:.0f} | {r['backlash_arcmin']:.1f} | {x['eff']:.2f} | "
                     f"{r['mass']:.2f} | {r['price']:.0f} | {x['lost']:.2f} | {x['status']} | {why(x)} |")
        L.append("")
    out = ROOT / "docs" / "generated" / "transmission_trade.md"
    out.write_text("\n".join(L), encoding="utf-8")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
