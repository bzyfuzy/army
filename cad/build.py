"""Build, check and export the BZY-ARM CAD.

    .venv/Scripts/python cad/build.py            # full build + exports
    .venv/Scripts/python cad/build.py --check    # checks only, no export

Outputs (cad/out/):
    step/<PID>.step          every unique part, world (home-pose) coordinates
    stl/<PID>.stl, 3mf/<PID>.3mf   printed parts in PRINT orientation, on the bed
    BZY-ARM-V1.step          coloured assembly, home pose
    BZY-ARM-V1-exploded.step exploded by kinematic link
    BZY-ARM-V1.glb           viewer mesh
    bom.csv, kinematics.json
and docs/generated/cad_report.md. Exit code 1 if any check fails.

    --concept A|B|C   exterior concept (default: cad.toml [skin].concept)
    --no-sweep        skip the joint-rotation collision sweeps (faster)
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import sys
import time
from collections import OrderedDict, defaultdict
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "calc"))

from bzycad.assembly import build  # noqa: E402
from bzycad.geom import V, auto_orient, mesh, overhang  # noqa: E402
from bzycad.params import P  # noqa: E402

LINKS = ["base", "link1", "link2", "link3", "link4", "link5", "link6"]
EXPLODE = {"base": (0, 0, 0), "link1": (0, 0, 60), "link2": (0, 0, 120), "link3": (60, -60, 180),
           "link4": (120, -90, 180), "link5": (180, -120, 180), "link6": (240, -120, 180)}
INTERFERENCE_TOL = 1.0   # mm^3
LINK_IDX = {l: i for i, l in enumerate(LINKS)}
JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
JCHILD = {j: i + 1 for i, j in enumerate(JOINTS)}
SUPPORT_FREE_MM2 = 150.0   # below this unsupported area a part is rated 'no supports'


def mass_kg(p) -> float:
    if p.mass_kg is not None:
        return p.mass_kg * p.qty
    vol_cm3 = p.solid.Volume() / 1000.0
    if p.kind == "printed":
        prof = P.cad["print_profile"][p.profile]
        return vol_cm3 * P.density(p.material) * prof["fill_factor"] / 1000.0
    mat = "al" if p.material.startswith("al") else "steel"
    return vol_cm3 * P.density(mat) / 1000.0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="checks only, no file export")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    ap.add_argument("--concept", default=None)
    ap.add_argument("--no-sweep", action="store_true")
    a = ap.parse_args(argv)
    t0 = time.time()
    B = build(a.concept)
    parts = B.parts
    print(f"built {len(parts)} part records in {time.time() - t0:.1f} s")

    # ---------------------------------------------------------- per-part data
    rows = []
    maxp = P.cad["print"]["max_part"]
    for p in parts:
        s = p.solid
        valid = s.isValid()
        bb = s.BoundingBox()
        r = dict(p=p, valid=valid, vol=s.Volume(), bbox=(bb.xlen, bb.ylen, bb.zlen), mass=mass_kg(p),
                 com=cq.Shape.centerOfMass(s))
        if p.kind == "printed":
            if p.print_rot == "auto":
                p.print_rot, p.overhang_mm2 = auto_orient(s, maxp)
            else:
                v, t = mesh(s)
                p.overhang_mm2 = overhang(v, t, p.print_rot)[0]
            p.supports = "none" if p.overhang_mm2 < SUPPORT_FREE_MM2 else f"local, {p.overhang_mm2 / 100:.1f} cm2"
            if p.supports != "none" and p.support_note:
                p.supports += f" ({p.support_note})"
            pb = p.print_shape().BoundingBox(tolerance=0.01)
            r["print_bbox"] = (pb.xlen, pb.ylen, pb.zlen)
            r["fits"] = max(r["print_bbox"]) <= maxp + 1e-6
            prof = P.cad["print_profile"][p.profile]
            r["filament_g"] = r["vol"] / 1000 * P.density(p.material) * prof["fill_factor"]
            r["print_h"] = r["vol"] * prof["fill_factor"] / P.cad["density"]["volumetric_rate"] / 3600 + 0.25
        rows.append(r)
    printed = [r for r in rows if r["p"].kind == "printed"]
    for r in rows:
        if not r["valid"]:
            B.check(f"valid solid {r['p'].pid}", False, "OCC isValid() == False")
    oversize = [r for r in printed if not r["fits"]]
    B.check("Every printed part <= 100 mm in print orientation", not oversize,
            ", ".join(f"{r['p'].pid} {max(r['print_bbox']):.1f}" for r in oversize) or
            f"{len(printed)} printed records, largest {max(max(r['print_bbox']) for r in printed):.1f} mm")
    skin_sup = [r for r in printed if r["p"].layer == "skin" and r["p"].overhang_mm2 >= SUPPORT_FREE_MM2]
    undoc = [r for r in skin_sup if not r["p"].support_note]
    n_skin = sum(1 for r in printed if r["p"].layer == "skin")
    B.check("Exterior (skin) parts print without supports, or carry a documented exception", not undoc,
            ", ".join(f"{r['p'].pid} {r['p'].overhang_mm2 / 100:.1f} cm2" for r in undoc) or
            f"{n_skin} skin parts; {n_skin - len(skin_sup)} support-free (< {SUPPORT_FREE_MM2 / 100:.1f} cm2)"
            + ("; documented exceptions: " + ", ".join(f"{r['p'].pid} {r['p'].overhang_mm2 / 100:.1f} cm2"
                                                     for r in skin_sup) if skin_sup else ""))
    bed = P.cad["print"]["bed"]
    B.check("Every printed part fits the Voron 0.2 bed", all(max(r["print_bbox"]) <= bed for r in printed), f"bed {bed} mm")

    # --------------------------------------------------------- interference
    t1 = time.time()
    clashes = []
    bbs = [(r, r["p"].solid.BoundingBox()) for r in rows]
    for (ra, ba), (rb, bbb) in itertools.combinations(bbs, 2):
        if (ba.xmax < bbb.xmin or bbb.xmax < ba.xmin or ba.ymax < bbb.ymin or bbb.ymax < ba.ymin
                or ba.zmax < bbb.zmin or bbb.zmax < ba.zmin):
            continue
        try:
            v = ra["p"].solid.intersect(rb["p"].solid).Volume()
        except Exception:  # noqa: BLE001
            v = -1
        if v > INTERFERENCE_TOL or v < 0:
            clashes.append((ra["p"].pid, rb["p"].pid, v))
    B.check("No interference between parts (home pose)", not clashes,
            "; ".join(f"{x} x {y}: {v:.1f} mm3" for x, y, v in clashes) or f"checked in {time.time() - t1:.0f} s")

    # ------------------------------------------------- joint sweep + service
    sweep = {} if a.no_sweep else joint_sweep(B, rows)
    for j, res in sweep.items():
        B.check(f"{j} rotation: configured limits {res['limits']} collision-free (single-joint sweep)", res["ok"], res["detail"])
    service = service_check(B, rows)
    for name, ok, det in service:
        B.check(f"Service access: {name}", ok, det)

    # ----------------------------------------------------------- mass audit
    audit = mass_audit(rows, B.kin)
    for name, ok, det in audit["checks"]:
        B.check(name, ok, det)

    # --------------------------------------------------------------- exports
    if not a.check:
        export(B, rows, a.out)
    write_report(B, rows, audit, clashes, sweep, service)
    nfail = sum(1 for _, ok, _ in B.checks if not ok)
    for name, ok, det in B.checks:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {det}")
    print(f"total {time.time() - t0:.0f} s, {nfail} failing checks")
    return 1 if nfail else 0


# --------------------------------------------------------------------------- #
def _rot(shape, kin, j, ang):
    o = V(*kin["joints"][j]["origin"])
    return shape.rotate(o, o + V(*kin["joints"][j]["axis"]), ang)


def posed(shape, link, pose, kin):
    """Forward kinematics on a home-pose shape: rotate about home axes, distal first."""
    for j in JOINTS[::-1]:
        ang = (pose or {}).get(j, 0.0)
        if ang and LINK_IDX[link] >= JCHILD[j]:
            shape = _rot(shape, kin, j, ang)
    return shape


def _overlap(a, b, m=0.0):
    return not (a.xmax < b.xmin - m or b.xmax < a.xmin - m or a.ymax < b.ymin - m or b.ymax < a.ymin - m
                or a.zmax < b.zmin - m or b.zmax < a.zmin - m)


def _first_clash(movers, fixed):
    for pm, sm in movers:
        bm = sm.BoundingBox()
        for pf, sf, bf in fixed:
            if not _overlap(bm, bf):
                continue
            try:
                v = sm.intersect(sf).Volume()
            except Exception:  # noqa: BLE001
                v = 0.0
            if v > INTERFERENCE_TOL:
                return pm.pid, pf.pid, v
    return None


def joint_sweep(B, rows, step: float = 10.0) -> dict:
    """Rotate each joint alone (others at home) from 0 to each configured limit;
    report the first contact between any distal and any proximal part."""
    kin, lim = B.kin, P.arm["joint_limits_deg"]
    allp = [(r["p"], r["p"].solid) for r in rows if r["p"].sweep]
    out = {}
    t0 = time.time()
    for j in JOINTS:
        ci = JCHILD[j]
        fixed = [(p, s, s.BoundingBox()) for p, s in allp if LINK_IDX[p.link] < ci]
        dist = [(p, s) for p, s in allp if LINK_IDX[p.link] >= ci]
        lo, hi = lim[j]
        free, hits = {}, {}
        for sgn, L in ((1, hi), (-1, lo)):
            angs = [k * step for k in range(1, int(abs(L) // step) + 1)]
            if not angs or abs(angs[-1] - abs(L)) > 1e-6:
                angs.append(abs(L))
            free[sgn] = 0.0
            for a in angs:
                c = _first_clash([(p, _rot(s, kin, j, sgn * a)) for p, s in dist], fixed)
                if c:
                    lo_a, hi_a = abs(free[sgn]), a            # refine the contact angle to ~1 deg
                    while hi_a - lo_a > 1.0:
                        mid = (lo_a + hi_a) / 2
                        cm = _first_clash([(p, _rot(s, kin, j, sgn * mid)) for p, s in dist], fixed)
                        if cm:
                            hi_a, c = mid, cm
                        else:
                            lo_a = mid
                    free[sgn] = sgn * lo_a
                    hits[sgn] = (sgn * hi_a, c)
                    break
                free[sgn] = sgn * a
        ok = not hits
        det = f"free {free[-1]:+.1f}..{free[1]:+.1f} deg"
        for sgn, (a, (pm, pf, v)) in hits.items():
            det += f"; contact at {a:+.1f}: {pm} x {pf} ({v:.0f} mm3)"
        out[j] = dict(ok=ok, detail=det, free=(free[-1], free[1]), hits=hits, limits=f"[{lo:+.0f}, {hi:+.0f}]")
        print(f"  sweep {j}: {det}  ({time.time() - t0:.0f} s)")
    return out


def service_check(B, rows, step: float = 4.0):
    """Remove each service cover along its direction (in its link frame, at the
    given pose); it must not hit any part that is still in place."""
    by_pid = {}
    for r in rows:
        by_pid.setdefault(r["p"].pid, []).append(r["p"])
    res = []
    for name, pids, d, dist, pose in B.service:
        placed_ = [(p, posed(p.solid, p.link, pose, B.kin)) for p in (r["p"] for r in rows)]
        placed_ = [(p, s, s.BoundingBox()) for p, s in placed_]
        removed, block = set(), None
        for pid in pids:
            for prt in by_pid.get(pid, []):
                s0 = posed(prt.solid, prt.link, pose, B.kin)
                tip = posed(cq.Vertex.makeVertex(*d), prt.link, pose, B.kin).Center()
                org = posed(cq.Vertex.makeVertex(0, 0, 0), prt.link, pose, B.kin).Center()
                dv = (tip - org).normalized()
                others = [(p, s, bb) for p, s, bb in placed_ if p.pid not in removed and p.pid != pid]
                n = max(1, int(dist / step))
                for k in range(1, n + 1):
                    c = _first_clash([(prt, s0.translate(dv * (dist * k / n)))], others)
                    if c:
                        block = (pid, c[1], dist * k / n)
                        break
                if block:
                    break
            removed.add(pid)
            if block:
                break
        res.append((name, block is None, f"{len(pids)} part(s) removed {dist:.0f} mm along their axis" if block is None
                    else f"{block[0]} blocked by {block[1]} after {block[2]:.0f} mm"))
    return res


def mass_audit(rows, kin) -> dict:
    from armcalc.model import ArmModel, load
    model = ArmModel(load(ROOT / "config/arm.toml"), load(ROOT / "config/catalog.toml"))
    g = 9.81
    H, L2 = P.H, P.L2
    link_mass = defaultdict(float)
    x3 = kin["joints"]["J3"]["origin"][0]          # J3 axis x (includes D_BASE)
    y2 = kin["joints"]["J2"]["origin"][1]
    t2 = t3 = 0.0
    tilt2 = tilt3 = 0.0                              # moments about the J2 / J3 unit bearings (lateral levers)
    red2, red3 = P.reducer("J2"), P.reducer("J3")
    yb2 = P.s["hub_width"] / 2 + red2["out_proj"] + red2["len"] / 2
    yb3 = kin["J3_fix_y"] - red3["len"] / 2
    for r in rows:
        p, m, c = r["p"], r["mass"], r["com"]
        link_mass[p.link] += m
        if p.link == "link2":
            t2 += g * m * (c.z - H) / 1000
        elif p.link in ("link3", "link4", "link5", "link6"):
            t2 += g * m * (L2 + c.x - x3) / 1000
            t3 += g * m * (c.x - x3) / 1000
            tilt3 += g * m * abs(c.y - yb3) / 1000
        if p.link in ("link2", "link3", "link4", "link5", "link6"):
            tilt2 += g * m * abs(c.y - (y2 + yb2)) / 1000
    # add payload + harness exactly as the sizing model has them
    extra2 = sum(g * i.m * i.x for i in model.items if i.name in ("payload + tool", "harness (upper)", "harness (forearm)"))
    extra3 = sum(g * i.m * (i.x - model.x3) for i in model.items if i.name in ("payload + tool", "harness (forearm)"))
    cad2, cad3 = t2 + extra2, t3 + extra3
    yf = kin["elbow_offset_y"]
    mp = model.m_payload
    tilt2 += g * mp * abs(yf - (y2 + yb2)) / 1000
    tilt3 += g * mp * abs(yf - yb3) / 1000
    dyn = P.arm["safety"]["structural_dyn_factor"]
    cat_b = P.cat["bearing"]
    mr2 = cat_b[P.arm["joints"]["J2"]["bearing"]]["moment_rating"]
    mr3 = cat_b[P.arm["joints"]["J3"]["bearing"]]["moment_rating"]
    calc2, calc3 = model.gravity_torque("J2"), model.gravity_torque("J3")
    j4 = [r for r in rows if r["p"].pid in ("PUR-J4-GEARBOX", "PUR-J4-MOTOR")]
    x4 = (sum(r["mass"] * r["com"].x for r in j4) / sum(r["mass"] for r in j4) - x3) / 1000 if j4 else 0.0
    x4_model = P.arm["geometry"]["j4_drive_pos"]
    moving = sum(v for k, v in link_mass.items() if k != "base")
    tol = 0.10
    checks = [
        ("Mass audit: J2 gravity torque CAD vs sizing model (±10 %)", abs(cad2 / calc2 - 1) <= tol,
         f"CAD {cad2:.2f} Nm vs model {calc2:.2f} Nm ({(cad2 / calc2 - 1) * 100:+.1f} %)"),
        ("Mass audit: J3 gravity torque CAD vs sizing model (±10 %)", abs(cad3 / calc3 - 1) <= tol,
         f"CAD {cad3:.2f} Nm vs model {calc3:.2f} Nm ({(cad3 / calc3 - 1) * 100:+.1f} %)"),
        ("J4 drive CoM: CAD vs arm.toml j4_drive_pos (±5 mm)", abs(x4 - x4_model) <= 0.005,
         f"CAD {x4 * 1000:+.1f} mm vs model {x4_model * 1000:+.1f} mm from the J3 axis"),
        ("J2 unit output bearing: tilting moment of cantilevered arm (x dyn factor) <= rating",
         dyn * tilt2 <= mr2, f"{dyn:.0f} x {tilt2:.1f} = {dyn * tilt2:.1f} Nm vs {mr2:.0f} Nm (assumed rating)"),
        ("J3 unit output bearing: tilting moment of cantilevered forearm (x dyn factor) <= rating",
         dyn * tilt3 <= mr3, f"{dyn:.0f} x {tilt3:.1f} = {dyn * tilt3:.1f} Nm vs {mr3:.0f} Nm (assumed rating)"),
    ]
    return dict(link_mass=dict(link_mass), cad2=cad2, cad3=cad3, calc2=calc2, calc3=calc3, moving=moving,
                model_moving=model.total_mass() - model.drives["J1"].mass, checks=checks)


def export(B, rows, out: Path):
    for sub in ("step", "stl", "3mf"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    seen = set()
    for r in rows:
        p = r["p"]
        if p.pid in seen:
            continue
        seen.add(p.pid)
        cq.exporters.export(cq.Workplane(obj=p.solid), str(out / "step" / f"{p.pid}.step"))
        if p.kind == "printed":
            ps = cq.Workplane(obj=p.print_shape())
            cq.exporters.export(ps, str(out / "stl" / f"{p.pid}.stl"), tolerance=0.02, angularTolerance=0.1)
            cq.exporters.export(ps, str(out / "3mf" / f"{p.pid}.3mf"), tolerance=0.02, angularTolerance=0.1)
    assy, ex = cq.Assembly(name="BZY-ARM-V1"), cq.Assembly(name="BZY-ARM-V1-exploded")
    for i, r in enumerate(rows):
        p = r["p"]
        col = cq.Color(*p.color)
        assy.add(p.solid, name=f"{p.pid}_{i}", color=col)
        ex.add(p.solid.translate(cq.Vector(*EXPLODE[p.link])), name=f"{p.pid}_{i}", color=col)
    assy.export(str(out / "BZY-ARM-V1.step"))
    ex.export(str(out / "BZY-ARM-V1-exploded.step"))
    try:
        assy.export(str(out / "BZY-ARM-V1.glb"))
    except Exception as e:  # noqa: BLE001
        print("glb export skipped:", e)
    (out / "kinematics.json").write_text(json.dumps(B.kin, indent=1), encoding="utf-8")
    manifest = {r["p"].pid: dict(link=r["p"].link, kind=r["p"].kind, name=r["p"].name, material=r["p"].material,
                                  maturity=r["p"].maturity, layer=r["p"].layer) for r in rows}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1), encoding="utf-8")
    write_bom(B, rows, out / "bom.csv")


def write_bom(B, rows, path: Path):
    groups: "OrderedDict[str, list]" = OrderedDict()
    for r in rows:
        groups.setdefault(r["p"].pid, []).append(r)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["PID", "Qty", "Kind", "Description", "Material", "Process / profile", "Mass each [g]",
                    "Filament each [g]", "Print time each [h]", "Print bbox [mm]", "Supports", "Link", "Layer", "Maturity", "Notes"])
        for pid, rs in groups.items():
            p = rs[0]["p"]
            qty = sum(r["p"].qty for r in rs)
            r0 = rs[0]
            each = r0["mass"] / p.qty * 1000
            w.writerow([pid, qty, p.kind, p.name, p.material,
                        p.process or (f"{p.profile}: {P.cad['print_profile'][p.profile]['walls']} walls, "
                                      f"{P.cad['print_profile'][p.profile]['infill']}" if p.kind == "printed" else ""),
                        f"{each:.0f}", f"{r0.get('filament_g', 0):.0f}" if p.kind == "printed" else "",
                        f"{r0.get('print_h', 0):.1f}" if p.kind == "printed" else "",
                        "x".join(f"{v:.0f}" for v in r0["print_bbox"]) if p.kind == "printed" else "",
                        p.supports if p.kind == "printed" else "", p.link, p.layer, p.maturity, p.notes])
        agg = defaultdict(int)
        where = defaultdict(set)
        for fs in B.fasteners:
            agg[fs.spec] += fs.qty
            where[fs.spec].add(fs.where)
        for spec, q in sorted(agg.items()):
            w.writerow(["FAST", q, "fastener", spec, "steel 12.9 / A2", "", "", "", "", "", "", "", "", "std", "; ".join(sorted(where[spec]))])


def write_report(B, rows, audit, clashes, sweep=None, service=None):
    out = ROOT / "docs" / "generated" / "cad_report.md"
    L = ["# BZY-ARM V1 — CAD Build Report (generated)\n",
         f"> Generated by `cad/build.py` from `config/arm.toml`, `catalog.toml`, `cad.toml`. Do not edit by hand.\n",
         "> **Maturity:** L1 = purchased-part interface envelope; L2 = detailed geometry pending vendor data "
         "and FEA; L3 = released for manufacture. **No part is L3 yet.**\n",
         "## Checks\n", "| Check | Result | Detail |", "|---|---|---|"]
    for name, ok, det in B.checks:
        L.append(f"| {name} | {'PASS' if ok else '**FAIL**'} | {det} |")
    L += ["\n## Printed parts\n",
          "| PID | Qty | Layer | Material | Print bbox [mm] | ≤100 | Overhang [cm²] | Supports | Filament [g] | Est. time [h] | Orientation |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    seen = {}
    for r in rows:
        if r["p"].kind != "printed":
            continue
        seen.setdefault(r["p"].pid, [r, 0])[1] += 1
    tot_g = tot_h = 0
    for pid, (r, q) in seen.items():
        p = r["p"]
        tot_g += r["filament_g"] * q
        tot_h += r["print_h"] * q
        orient = p.orient_note or ("auto: " + (", ".join(f"rot {ax} {ang:+.0f}" for ax, ang in p.print_rot) or "as modelled"))
        L.append(f"| {pid} | {q} | {p.layer} | {p.material} | {' × '.join(f'{v:.1f}' for v in r['print_bbox'])} | "
                 f"{'yes' if r['fits'] else '**NO**'} | {p.overhang_mm2 / 100:.1f} | {p.supports} | {r['filament_g']:.0f} | "
                 f"{r['print_h']:.1f} | {orient} |")
    L.append(f"\n**Total printed: {tot_g:.0f} g filament, ≈ {tot_h:.0f} h machine time** "
             "(volumetric estimate; replace with slicer figures in Phase 6).\n")
    L += ["## Metal and purchased parts\n", "| PID | Kind | Description | Mass [g] | Process | Maturity |", "|---|---|---|---|---|---|"]
    done = set()
    for r in rows:
        p = r["p"]
        if p.kind == "printed" or p.pid in done:
            continue
        done.add(p.pid)
        L.append(f"| {p.pid} | {p.kind} | {p.name} | {r['mass'] * 1000:.0f} | {p.process} | {p.maturity} |")
    L += ["\n## Mass audit (CAD → sizing model)\n",
          "| Link | CAD mass [kg] |", "|---|---|"]
    for k in LINKS:
        L.append(f"| {k} | {audit['link_mass'].get(k, 0):.3f} |")
    L.append(f"\nMoving mass (excl. base, payload, harness): CAD {audit['moving']:.2f} kg vs sizing model "
             f"{audit['model_moving']:.2f} kg.\n")
    L.append(f"J2 gravity torque (extended, rated payload + harness from model): CAD {audit['cad2']:.2f} Nm vs model "
             f"{audit['calc2']:.2f} Nm. J3: CAD {audit['cad3']:.2f} vs {audit['calc3']:.2f} Nm.\n")
    if sweep:
        L += ["\n## Joint rotation sweeps (single joint, others at home)\n",
              "| Joint | Configured limits [deg] | Result |", "|---|---|---|"]
        for j, r in sweep.items():
            L.append(f"| {j} | {r['limits']} | {r['detail']} |")
        L.append("\nMulti-joint self-collision (e.g. wrist against base) is checked in the MuJoCo model (Phase 10).\n")
    if service:
        L += ["\n## Service access (cover removal paths)\n", "| Access to | Result | Detail |", "|---|---|---|"]
        for name, ok, det in service:
            L.append(f"| {name} | {'PASS' if ok else '**FAIL**'} | {det} |")
    L += ["\n## Kinematics (home pose, mm)\n", "```json", json.dumps(B.kin, indent=1), "```\n"]
    out.write_text("\n".join(L), encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
