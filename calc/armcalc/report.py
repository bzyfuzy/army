"""Markdown + JSON report generation for the sizing model."""
from __future__ import annotations

import datetime as _dt
import itertools
import json
import math

from .model import JOINTS, ArmModel


def _f(v, nd=2):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "PASS" if v else "**FAIL**"
    if isinstance(v, float):
        if math.isinf(v):
            return "inf"
        if abs(v) >= 1e5:
            return f"{v:.2e}"
        return f"{v:.{nd}f}"
    return str(v)


def _table(headers, rows) -> str:
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        out.append("| " + " | ".join(_f(c) for c in r) + " |")
    return "\n".join(out)


def comparison_matrix(model: ArmModel, joint: str) -> list[dict]:
    """Evaluate every compatible drive x stage for one joint, holding the other
    joints at their configured selections. 'system_ok' re-checks every joint
    because a heavier distal drive loads all proximal joints."""
    rows = []
    for (did, d), (sid, s) in itertools.product(model.cat["drive"].items(), model.cat["stage"].items()):
        if d["frame"] not in s["fits"]:
            continue
        m = model.with_drive(joint, did, sid)
        r = m.joint_requirements(joint)
        sys_ok = all(m.joint_requirements(j)["ok"] for j in JOINTS)
        defl = m.deflection_budget()
        rows.append(dict(drive=did, stage=sid, r=r, system_ok=sys_ok,
                         lost_mm=defl["lost_total"] * 1000, defl_mm=defl["static_total"] * 1000,
                         printed=m.drives[joint].printed,
                         unverified=m.drives[joint].unverified))
    rows.sort(key=lambda x: (not x["r"]["ok"], not x["system_ok"], x["r"]["price"], x["r"]["mass"]))
    return rows


def render(model: ArmModel, matrix_rows: int = 8) -> tuple[str, dict]:
    S = model.summary()
    a = model.arm
    L = []
    L.append("# BZY-ARM V1 — Joint Sizing Report (generated)\n")
    L.append(f"> Generated {_dt.date.today().isoformat()} by `python -m armcalc` from "
             "`config/arm.toml` + `config/catalog.toml`. **Do not edit by hand** — change the "
             "parameters and regenerate.\n")
    L.append("> Catalog entries marked *unverified/assumed* must be confirmed against datasheets "
             "or test data before the design freeze (see `docs/04_drive_selection.md`).\n")

    # ---- geometry
    L.append("## 1. Geometry and mass budget\n")
    L.append(_table(["Quantity", "Value"], [
        ["Reach J2 axis → flange [mm]", model.reach * 1000],
        ["Upper arm L2 [mm]", model.L2 * 1000],
        ["Forearm L3 (J3 → wrist centre) [mm]", model.L3 * 1000],
        ["Wrist d6 (J5 → flange) [mm]", model.d6 * 1000],
        ["Payload + tool allowance [kg]", model.m_payload],
        ["Payload CoM beyond flange [mm]", a["requirements"]["payload_com_axial"] * 1000],
        ["Robot moving mass excl. payload [kg]", model.total_mass()],
    ]) + "\n")
    L.append("Lumped masses in the worst-case horizontal pose (x measured from the J2 axis):\n")
    L.append(_table(["Item", "Link", "m [kg]", "x [mm]", "Note"],
                    [[i.name, i.link, i.m, i.x * 1000, i.note] for i in model.items]) + "\n")

    # ---- joint requirements
    L.append("## 2. Joint torque requirements vs. selected drivetrains\n")
    L.append("Required continuous = SF_cont × (gravity + friction); required peak = "
             "SF_peak × (gravity + (J_load + J_reflected)·α + friction). "
             f"SF_cont = {a['safety']['sf_continuous']}, SF_peak = {a['safety']['sf_peak']}.\n")
    hdr = ["Joint", "Drive + stage", "Ratio", "τ_grav", "J_load [kg·m²]", "J_refl", "τ_acc",
           "Req cont", "Avail cont", "Margin", "Req peak", "Avail peak", "Margin",
           "Speed req/avail [°/s]", "Result"]
    rows = []
    for j in JOINTS:
        r = S["reqs"][j]
        d = model.drives[j]
        rows.append([j, f"{d.drive_id} + {d.stage_id}", r["ratio"], r["gravity"], r["inertia_load"],
                     r["inertia_reflected"], r["accel"], r["req_cont"], r["avail_cont"], r["margin_cont"],
                     r["req_peak"], r["avail_peak"], r["margin_peak"],
                     f"{r['req_speed']:.0f} / {r['avail_speed']:.0f}", r["ok"]])
    L.append(_table(hdr, rows) + "\n")
    r2 = S["reqs"]["J2"]
    if "brake_req" in r2:
        L.append(f"J2 fail-safe brake: holding {r2['brake_hold']:.1f} Nm at output vs. required "
                 f"{r2['brake_req']:.1f} Nm (SF {a['safety']['sf_brake']} × worst gravity) → "
                 f"{_f(r2['checks']['brake'])}\n")

    # ---- matrices
    L.append("## 3. Per-axis drivetrain comparison matrix\n")
    L.append("All compatible drive × stage combinations in the catalog, evaluated with the other "
             "five joints held at their selection. *System* re-checks all joints (a heavier distal "
             "drive raises proximal torque). Sorted: passing → cheapest → lightest. "
             f"Top {matrix_rows} shown per joint; full data in `joint_sizing.json`.\n")
    mats = {}
    for j in JOINTS:
        mrows = comparison_matrix(model, j)
        mats[j] = mrows
        L.append(f"### {j}\n")
        L.append(_table(
            ["Drive", "Stage", "Ratio", "Cont avail/req", "Peak avail/req", "Speed [°/s]",
             "Backlash [′]", "k [Nm/rad]", "Mass [kg]", "Price [$]", "Joint", "System", "Printed", "Data"],
            [[x["drive"], x["stage"], x["r"]["ratio"],
              f"{x['r']['avail_cont']:.1f}/{x['r']['req_cont']:.1f}",
              f"{x['r']['avail_peak']:.1f}/{x['r']['req_peak']:.1f}",
              x["r"]["avail_speed"], x["r"]["backlash_arcmin"], x["r"]["stiffness"],
              x["r"]["mass"], x["r"]["price"], x["r"]["ok"], x["system_ok"],
              "yes" if x["printed"] else "", ", ".join(x["unverified"]) or "verified"]
             for x in mrows[:matrix_rows]]) + "\n")

    # ---- structure
    L.append("## 4. Link tubes (metal spine)\n")
    L.append(f"Root bending stress includes dynamic factor {a['safety']['structural_dyn_factor']}; "
             f"required yield SF ≥ {a['safety']['sf_yield_metal']}.\n")
    L.append(_table(["Link", "Tube OD×t [mm]", "Free length [mm]", "M_root [Nm]", "σ [MPa]", "SF yield",
                     "End δ [mm]", "End θ [mrad]", "→ flange [mm]"],
                    [[k, f"{t['od']*1000:.0f}×{t['wall']*1000:.1f}", t["free_length"] * 1000, t["M_root"],
                      t["sigma"] / 1e6, t["sf_yield"], t["delta_end"] * 1000, t["theta_end"] * 1000,
                      t["flange_contrib"] * 1000] for k, t in S["tubes"].items()]) + "\n")

    # ---- deflection
    D = S["defl"]
    L.append("## 5. Flange deflection and lost-motion budget (rated payload, worst pose)\n")
    rows = [[f"{j} joint compliance", D["compliance"][j] * 1000] for j in D["compliance"]]
    rows += [[f"{k} tube bending", v * 1000] for k, v in D["tubes"].items()]
    rows += [["**Static total**", D["static_total"] * 1000],
             ["Limit", a["safety"]["max_flange_deflection_mm"]]]
    L.append(_table(["Contribution", "mm"], rows) + "\n")
    L.append("Static sag is largely repeatable and is removed by gravity compensation + a "
             "payload-aware stiffness model in MotionCore; lost motion (backlash) is not.\n")
    L.append(_table(["Joint", "Backlash [′]", "Lever [mm]", "Lost motion [mm]"],
                    [[j, model.drives[j].backlash_rad / math.pi * 180 * 60, D["lever"][j] * 1000,
                      D["lost_motion"][j] * 1000] for j in JOINTS] +
                    [["**Total (worst-case sum)**", "", "", D["lost_total"] * 1000],
                     ["Limit", "", "", a["safety"]["max_lost_motion_mm"]]]) + "\n")

    # ---- bearings & shafts
    L.append("## 6. Joint bearings and shafts\n")
    L.append(_table(["Joint", "Bearing", "P eq [N]", "L10h [h]", "s0", "Seat p [MPa]", "PETG seat", "PA-CF seat", "Result"],
                    [[j, b["bearing"], b["P"], b["L10h"], b["s0"], b["seat_pressure"] / 1e6,
                      b["seat_ok_petg"], b["seat_ok_pacf"], b["ok"]] for j, b in S["bearings"].items()]) + "\n")
    L.append(f"J1 overturning moment at base bearing (static): {model.moment_about_J1():.1f} Nm.\n")
    L.append(_table(["Joint", "Design torque [Nm]", "Bending [Nm]", "Min solid C45 shaft [mm]"],
                    [[j, s["T"], s["M"], s["d_min"] * 1000] for j in JOINTS
                     for s in [model.shaft_diameter(j)]]) + "\n")

    # ---- sweep
    L.append("## 7. Reach sensitivity (same drivetrains)\n")
    sweep = []
    for reach in (0.40, 0.45, 0.50, 0.55, 0.60):
        m = model.with_reach(reach)
        s = m.summary()
        sweep.append([reach * 1000, s["reqs"]["J2"]["gravity"], s["reqs"]["J2"]["margin_cont"],
                      s["reqs"]["J3"]["gravity"], s["reqs"]["J3"]["margin_cont"],
                      s["defl"]["static_total"] * 1000, s["defl"]["lost_total"] * 1000,
                      all(r["ok"] for r in s["reqs"].values())])
    L.append(_table(["Reach [mm]", "J2 τ_g [Nm]", "J2 cont margin", "J3 τ_g [Nm]", "J3 cont margin",
                     "Static δ [mm]", "Lost motion [mm]", "All joints"], sweep) + "\n")

    # ---- verdict
    L.append("## 8. Verdict\n")
    L.append(_table(["Check", "Result"], [[k, v] for k, v in S["checks"].items()]) + "\n")
    L.append(f"**Overall: {'PASS' if S['ok'] else 'FAIL — see rows above'}**\n")

    keys = ("ratio", "avail_cont", "req_cont", "avail_peak", "req_peak",
            "avail_speed", "backlash_arcmin", "stiffness", "mass", "price")
    matrix = {
        j: [dict(drive=x["drive"], stage=x["stage"], ok=x["r"]["ok"], system_ok=x["system_ok"],
                 **{k: x["r"][k] for k in keys}) for x in mats[j]]
        for j in JOINTS
    }
    return "\n".join(L), dict(summary=S, matrix=matrix)


def to_json(data) -> str:
    return json.dumps(_clean(data), indent=1, default=str)


def _clean(o):
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, list):
        return [_clean(v) for v in o]
    if isinstance(o, float) and (math.isinf(o) or math.isnan(o)):
        return None
    return o
