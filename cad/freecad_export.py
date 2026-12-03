"""Create a native FreeCAD document from the CadQuery build output.

Run (after cad/build.py):
    set QT_QPA_PLATFORM=offscreen
    "C:/Program Files/FreeCAD 1.1/bin/FreeCAD.exe" cad/freecad_export.py

Produces cad/out/BZY-ARM-V1.FCStd:
  * every part as a coloured solid, grouped by kinematic link (Base, Link1..Link6),
    with a sub-group per kind (Printed / Metal / Purchased)
  * a 'Parameters' spreadsheet with the governing values from config/*.toml
  * a 'Kinematics' spreadsheet with joint origins/axes (home pose)

The solids are NOT parametric inside FreeCAD. The parametric source is
config/*.toml + cad/bzycad. Change parameters there, re-run build.py, then
re-run this script.
"""
import json
import os
import sys
import tomllib

import FreeCAD as App
import Import

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "cad", "out")


def main():
    manifest = json.load(open(os.path.join(OUT, "manifest.json"), encoding="utf-8"))
    kin = json.load(open(os.path.join(OUT, "kinematics.json"), encoding="utf-8"))
    with open(os.path.join(ROOT, "config", "arm.toml"), "rb") as f:
        arm = tomllib.load(f)

    doc = App.newDocument("BZY_ARM_V1")
    Import.insert(os.path.join(OUT, "BZY-ARM-V1.step"), doc.Name)
    doc.recompute()

    pids = sorted(manifest, key=len, reverse=True)

    def pid_of(label):
        for p in pids:
            if label.startswith(p + "_") or label == p:
                return p
        return None

    groups = {}
    for link in ("base", "link1", "link2", "link3", "link4", "link5", "link6"):
        g = doc.addObject("App::DocumentObjectGroup", link.capitalize())
        groups[link] = {"_": g}
        for kind in ("printed", "metal", "purchased"):
            sub = doc.addObject("App::DocumentObjectGroup", f"{link.capitalize()}_{kind.capitalize()}")
            sub.Label = f"{link.capitalize()} – {kind}"
            g.addObject(sub)
            groups[link][kind] = sub

    moved = 0
    containers = [o for o in doc.Objects if o.TypeId == "App::Part"]
    for o in list(doc.Objects):
        if o.TypeId != "Part::Feature":
            continue
        pid = pid_of(o.Label)
        if pid is None:
            continue
        m = manifest[pid]
        gpl = o.getGlobalPlacement()
        for c in containers:
            if o in c.Group:
                c.removeObject(o)
        o.Placement = gpl
        groups[m["link"]][m["kind"]].addObject(o)
        o.addProperty("App::PropertyString", "PartID", "BZY", "Part ID").PartID = pid
        o.addProperty("App::PropertyString", "Material", "BZY", "Material").Material = m["material"]
        o.addProperty("App::PropertyString", "Maturity", "BZY", "L1 envelope / L2 detailed / L3 released").Maturity = m["maturity"]
        moved += 1
    for c in containers:
        if not c.Group or all(x.TypeId.startswith("App::") and x.TypeId != "App::Part" for x in c.Group):
            try:
                for x in list(c.Group):
                    if x.TypeId in ("App::Origin",):
                        continue
                doc.removeObject(c.Name)
            except Exception:  # noqa: BLE001
                pass

    # ---- parameters sheet (informational mirror of the TOML truth)
    sh = doc.addObject("Spreadsheet::Sheet", "Parameters")
    r, g = arm["requirements"], arm["geometry"]
    span = r["reach"] - g["wrist_length"]
    rows = [
        ("SOURCE", "config/arm.toml + catalog.toml + cad.toml (edit there, then rebuild)"),
        ("reach_mm", r["reach"] * 1000), ("payload_kg", r["payload"]), ("tool_allowance_kg", r["tool_allowance"]),
        ("base_height_mm", g["base_height"] * 1000), ("L2_upper_arm_mm", span * g["upper_arm_share"] * 1000),
        ("L3_forearm_mm", span * (1 - g["upper_arm_share"]) * 1000), ("d6_wrist_mm", g["wrist_length"] * 1000),
        ("elbow_offset_y_mm", kin["elbow_offset_y"]),
    ]
    for j, jc in arm["joints"].items():
        rows.append((f"{j}_drive", f"{jc['drive']} + {jc['stage']}"))
    for i, (k, v) in enumerate(rows, start=1):
        sh.set(f"A{i}", k)
        sh.set(f"B{i}", str(v) if isinstance(v, str) else f"{v:.3f}")

    ks = doc.addObject("Spreadsheet::Sheet", "Kinematics")
    for c, h in enumerate(["joint", "ox", "oy", "oz", "ax", "ay", "az", "parent", "child"]):
        ks.set(f"{'ABCDEFGHI'[c]}1", h)
    for i, (j, d) in enumerate(kin["joints"].items(), start=2):
        vals = [j, *[f"{v:.3f}" for v in d["origin"]], *[str(v) for v in d["axis"]], d["parent"], d["child"]]
        for c, v in enumerate(vals):
            ks.set(f"{'ABCDEFGHI'[c]}{i}", v)

    doc.recompute()
    path = os.path.join(OUT, "BZY-ARM-V1.FCStd")
    doc.saveAs(path)
    print(f"FCSTD_OK {moved} parts -> {path}")


try:
    main()
except Exception as e:  # noqa: BLE001
    import traceback
    traceback.print_exc()
    print("FCSTD_FAIL", e)
finally:
    try:
        import FreeCADGui
        FreeCADGui.getMainWindow().close()
    except Exception:  # noqa: BLE001
        pass
    os._exit(0)
