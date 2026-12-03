# Phase 5 — Parametric CAD

Status: **the parametric assembly, with the industrial-design exterior (concept A), builds and passes every
automated check. No part is released for manufacture (maturity L3).** The generated numbers are in
`docs/generated/cad_report.md`. The exterior design is in [06_industrial_design.md](06_industrial_design.md) and the
transmission choice in [07_transmission_trade.md](07_transmission_trade.md).

## How it works

```
config/arm.toml  ─┐
config/catalog.toml ─┼─► cad/bzycad (CadQuery 2.8) ─► checks ─► cad/out/{step,stl,3mf}, assemblies, BOM
config/cad.toml  ─┘     mechanical layer + skin layer  └─► docs/generated/cad_report.md
```

```sh
uv venv --python 3.12 .venv && uv pip install --python .venv/Scripts/python.exe cadquery   # once
.venv/Scripts/python.exe cad/build.py                 # build + checks + exports (~3 min with sweeps)
.venv/Scripts/python.exe cad/build.py --check         # checks only
.venv/Scripts/python.exe cad/build.py --no-sweep      # skip the joint-rotation sweeps (~40 s)
.venv/Scripts/python.exe cad/build.py --concept B     # build an alternative exterior concept (A/B/C)
.venv/Scripts/python.exe cad/render.py [--concepts]   # PNG renders in cad/out/
```

The build exits non-zero if any check fails. Changing the reach, a link share, a motor or a reducer in the TOML files
regenerates every part. That includes the covers, which are derived from the mechanical layout, never drawn
separately.

| Module | Content |
|---|---|
| `params.py` | Loads the three TOML files |
| `drive.py` | `DriveModule`: coaxial motor → PA-CF bell → plate → strain-wave unit (J1–J3, J5), with tie-rod points for the pod covers. `PlanetaryModule`: motor + planetary cartridge (J4) |
| `assembly.py` | Layout, mechanical parts, kinematics, layout checks. Hands a layout dict (`B.lay`) to the skin |
| `skin.py` | Exterior layer: base, shoulder, upper-arm "bone", forearm capsule, joint pods, J6 cap. Concepts A/B/C. Automatic ≤ 100 mm segmentation. Harness-chamber checks |
| `geom.py` | Primitives, plane splitting, tessellation, **overhang metric and automatic print orientation** |
| `build.py` | Validity, print size and supports, pairwise interference, **joint sweeps, service-removal simulation**, mass audit against `calc/`, exports, BOM, report |

Every `Part` carries `layer` = `mech` (structure, purchased) or `skin` (exterior). The BOM, manifest and FreeCAD
file group by it.

## FreeCAD

FreeCAD 1.1 is supported as a **native viewer and editor** for the generated geometry:

```sh
.venv/Scripts/python.exe cad/build.py
QT_QPA_PLATFORM=offscreen timeout 300 "C:/Program Files/FreeCAD 1.1/bin/FreeCAD.exe" cad/freecad_export.py
```

`cad/out/BZY-ARM-V1.FCStd` holds every part as a coloured solid, grouped Base / Link1–Link6 → printed / metal /
purchased. Each part carries `PartID`, `Material` and `Maturity` properties. The file also has `Parameters` and
`Kinematics` spreadsheets. FreeCAD's GUI process does not exit by itself after the script; the `timeout` ends it
once the file is saved.

The solids are **not parametric inside FreeCAD**. The parametric source stays `config/*.toml` + `cad/bzycad`.

## Automated checks (all passing, 2026-12-03)

* Every printed part is ≤ 100 mm in its computed print orientation (48 records, largest 99.8 mm) and fits the Voron bed.
* Skin parts print without supports, or carry a documented exception (48 of 49 support-free; `P-J6-CAP` documented).
* No interference between any two parts in the home pose (> 1 mm³).
* **Single-joint sweeps** over the configured limits, with the contact angle refined to 1°. All are free: J1 ±170, J2 ±100,
  J3 ±140, J4 ±180, J5 ±100, J6 ±360.
* **Service access:** 6 removal paths (J2/J3/J5 pods, J4 rear cap, J2 plug, J6 cap at J5 = +90°). In each, the named parts
  translate clear of the assembly.
* Harness wrap chambers at the J1–J5 crossings take the Ø6 bundle + 0.5 mm.
* J2 hub sweep clears the turntable (21 mm). Spherical wrist: J4/J5/J6 axes intersect, and the J6 housing stays inside R5s.
* J2→flange equals `reach`. `base_height` is consistent with the J1 stack and the hub sweep.
* J2 and J3 unit output bearings: the tilting moment (× dynamic factor 2) is within the rating.
* **Mass audit:** J2 gravity torque CAD 22.2 Nm vs model 20.3 Nm (+9.1 %), J3 +0.4 %. Gate ±10 %. J4 drive CoM: CAD vs
  `arm.toml` within ±5 mm. *J2 is close to the gate; see doc 06 §8.*

## Design decisions made during CAD

| Decision | Reason |
|---|---|
| Strain-wave **units** (integrated crossed-roller output bearing) on J1–J3, J5 | The unit carries all output moments, so the housings only react torque |
| J4 = planetary cartridge + own bearing nose | Doc 07. The forearm torsion box carries the reaction; the cartridge is serviceable from the rear |
| `base_height` → **235 mm** | J1 stack + hub sweep + turntable/skirt (checked) |
| Wrist mirrored (`wrist_side = -1`) | J5 pod clears the upper arm through J3 ±140° |
| J3 reducer position derived from the upper-arm cover width | Removes a hand-tuned parameter (`elbow_plate_y`) |
| J6: pancake NEMA17 + PG19 in a closed PA-CF housing | Spherical-wrist envelope, J5 bending stiffness |
| Forearm link: turned aluminium part (Ø30 journal, Ø28 tube, Ø56 wrist flange) | One turned part, stiffer and lighter than tube + clamps |
| Fixed-side bolts pass through **steel compression sleeves** in every printed bell and housing | Creep of the printed part cannot relax bolt preload |
| Cover fixings concealed: tie rods + spider + bayonet caps, internal M3 into inserts | Industrial-design brief: no visible fasteners |

## Part inventory (by kind)

| Kind | Items |
|---|---|
| Printed PA-CF (structural) | Motor bells J1–J3, J5; wrist A/B; J6 housing; pod spiders |
| Printed ASA (skin) | Base shell (8), skirt plinth, shoulder head, upper-arm bone shells (8), J2 plug, forearm capsule + rear cap, forearm cover, pod rings + caps (J2/J3/J5), J6 cap |
| Metal, custom | Base plate, J1 plate, standoffs, turntable, yoke, upper-arm hub, elbow collar, forearm torsion box, J4 nose, forearm link, tool flange (ISO 9409-1-31.5-4-M5) |
| Metal, stock | Ø40×2 6061-T6 upper-arm tube, 2×61806 (J4), dowels, 12.9 screws, sleeves, inserts, M3 tie rods |
| Purchased envelopes | 4 strain-wave units, 1 planetary 20:1, 1 PG19, 6 motors |

## What is still placeholder or missing (blocks L3 release)

1. **Reducer interfaces are assumed envelopes (A1).** Bolt circles, pilots and lengths for the strain-wave units and the PL42
   cartridge must come from the chosen vendors' drawings.
2. **FEA** of the printed structural parts (bells, wrist A/B, J6 housing) and the forearm torsion box.
3. **Mechanical end stops** are not modelled. Bayonets, spider nut traps and the hidden lock screws are described in notes,
   not modelled as features.
4. **Multi-joint and self-collision** checks belong in the digital twin (Phase 10). The sweeps here are single-joint.
5. **Manufacturing drawings** for the custom metal parts, with fits and tolerances. STEP files exist; drawings do not.
6. **Motor envelopes** for `cl23s_bk`, `cl17s` and `s17p` are assumed lengths.
7. **J2 torque margin** with CAD masses is ~2 % (doc 06 §8).
