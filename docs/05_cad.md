# Phase 5 — Parametric CAD

Status: **first full parametric assembly builds and passes all automated checks. No part is
released for manufacture (maturity L3).** The generated numbers are in
`docs/generated/cad_report.md`.

## How it works

```
config/arm.toml  ─┐
config/catalog.toml ─┼─► cad/bzycad (CadQuery 2.8) ─► checks ─► cad/out/{step,stl,3mf}, assemblies, BOM
config/cad.toml  ─┘                                   └─► docs/generated/cad_report.md
```

```sh
uv venv --python 3.12 .venv && uv pip install --python .venv/Scripts/python.exe cadquery   # once
.venv/Scripts/python.exe cad/build.py           # build + checks + exports (~15 s)
.venv/Scripts/python.exe cad/build.py --check   # checks only
.venv/Scripts/python.exe cad/render.py          # PNG renders in cad/out/
```

The build exits non-zero if any check fails. Changing the reach, a link share, a motor or a reducer
in the TOML files regenerates every part. The layout is computed, not drawn, so clearances, offsets
and stack heights follow automatically.

| Module | Content |
|---|---|
| `params.py` | Loads the three TOML files |
| `drive.py` | **One coaxial drive module** used for J1–J5: motor → printed PA-CF bell → structure plate → strain-wave unit. Also cutters for plate and hub interfaces |
| `assembly.py` | Layout, every custom part, segmentation, layout checks, kinematics |
| `build.py` | Validity, 100 mm print-orientation check, pairwise interference, mass audit against `calc/`, exports, BOM, report |

## FreeCAD

FreeCAD 1.1 is supported as a **native viewer and editor** for the generated geometry:

```sh
.venv/Scripts/python.exe cad/build.py
QT_QPA_PLATFORM=offscreen timeout 150 "C:/Program Files/FreeCAD 1.1/bin/FreeCAD.exe" cad/freecad_export.py
```

`cad/out/BZY-ARM-V1.FCStd` holds every part as a coloured solid, grouped Base / Link1–Link6 → printed /
metal / purchased. Each part carries `PartID`, `Material` and `Maturity` properties. The file also has
`Parameters` and `Kinematics` spreadsheets. (FreeCAD's GUI process does not exit by itself after the
script; the `timeout` ends it once the file is saved, after ~10 s.)

The solids are **not parametric inside FreeCAD**. The parametric source stays `config/*.toml` +
`cad/bzycad`. Edit there, rebuild, then regenerate the `.FCStd`. Making FreeCAD itself the parametric
source (PartDesign bodies driven by a spreadsheet) is possible, but it means porting the generator.

## Design language (from `inspire/`)

The reference images show a compact red/grey desktop 6-axis arm with a dimensioned kinematic sketch
(L_BASE, D_BASE, L_ARM, D_ELBOW, L_FOREARM, L_WRIST). We adopt its **layout and design language, not its
parts**. Our 1 kg / 500 mm requirement and strain-wave drives make every joint larger:

| Reference element | Adopted as | Parameter |
|---|---|---|
| L_BASE / L_ARM / L_FOREARM / L_WRIST | `base_height` 220 / L2 230 / L3 200 / d6 70 mm | arm.toml |
| D_BASE: J2 ahead of J1 | `shoulder_offset` = 30 mm | arm.toml |
| D_ELBOW: forearm raised above J3 | `elbow_rise` = 55 mm (no change to gravity levers in the worst pose) | arm.toml |
| Single-sided shoulder, no yoke | Cantilever on the J2 unit's crossed-roller bearing. Checked: 2 × 5.1 Nm against a 91 Nm rating | — |
| Square base with chamfered window | 4 identical chamfered quadrants, one recessed window per face (2 per side) | cad.toml `base_*` |
| Red joint housings, dark link covers | Red ASA covers + red-anodised joint metal, dark-grey "pill" clamshell covers on the upper arm and forearm | colours in assembly.py |

## Automated checks (all passing)

* Every printed part is ≤ 100 mm in its print orientation (21 records, largest 98.3 mm).
* No interference between any two parts in the home pose (> 1 mm³).
* J2 hub sweep clears the turntable by 6.1 mm. J6 motor sweep clears the wrist housing.
* J2 and J3 unit output bearings: the tilting moment of the cantilevered arm (× dynamic factor 2) is within the rating.
* Spherical wrist: J4, J5 and J6 axes intersect. J2 → flange equals `reach` exactly.
* `base_height` is consistent with the J1 stack and the hub sweep.
* **Mass audit:** J2 gravity torque from CAD mass properties is 20.4 Nm against 20.6 Nm in the
  sizing model (−0.9 %). J3 is 7.3 Nm against 7.8 Nm (−7.0 %). Gate: ±10 %. This closes the loop
  between the CAD and the Phase 3 calculations.

## Design decisions made during CAD

| Decision | Reason |
|---|---|
| Strain-wave **units** (integrated crossed-roller output bearing), not component sets | The unit carries all output moments. Joint housings only react torque, which makes printed and metal parts simpler and stiffer. Catalog masses and bearing data updated; sizing re-run and still passing |
| `base_height` 165 → **220 mm** | J1 stack (motor + bell + plate + unit) plus the J2 hub sweep radius of 58 mm. Checked automatically |
| Elbow lateral offset **y = −65 mm** | Forearm and J4 bell must clear the upper-arm collar through the full J3 range. The offset does not change gravity torques (it lies along the J2/J3 axes) |
| J4 motor behind the elbow, inside a metal box | Acts as a counterweight for J2/J3 and keeps the J4 module off the forearm |
| J6: pancake NEMA17 + PG19 | A standard-length motor would hit the forearm during J5 rotation |
| Forearm link: turned aluminium Ø28/Ø20 tube, not a clamped Ø32 tube | The 200 mm forearm leaves no free tube length between two clamps. One turned part is stiffer and lighter |
| Fixed-side bolts pass through **steel compression sleeves** in every printed bell and housing | Creep of the printed part cannot relax bolt preload (load-path rule in doc 02) |

## Part inventory (by kind)

| Kind | Items |
|---|---|
| Printed PA-CF (structural) | 5 motor bells, wrist housing A + B (split to stay ≤ 100 mm, with dowels and through-bolts), J6 cradle |
| Printed ASA (non-structural) | 4 identical base-shell quadrants (tongue and groove), 3 segmented motor covers (5 segments), 4 upper-arm clamshell halves with cable channel |
| Metal, custom | Base plate, J1 plate, 4 standoffs, turntable, 2 yoke angles, upper-arm hub, elbow collar, forearm box, forearm link, tool flange (ISO 9409-1-31.5-4-M5) |
| Metal, stock | Ø40×2 6061-T6 upper-arm tube, 6801 idler bearing, dowels, 12.9 screws, sleeves, inserts |
| Purchased envelopes | 5 strain-wave units, PG19, 6 motors |

## What is still placeholder or missing (blocks L3 release)

1. **Strain-wave interfaces are assumed envelopes (A1).** Bolt circles, pilots and lengths must
   come from the chosen vendor's drawing. Every dependent part regenerates once `cad.toml` is updated.
2. **FEA** of the printed structural parts (bells, wrist A/B, cradle) and of the forearm box,
   under the calc load cases. It is not done yet. The cradle is the most critical.
3. **Cable routing:** channels exist in the upper-arm shells and the J1 plate. Service loops for the
   J1 (±170°) and J4 (±180°) crossings, the forearm-box side covers and the J4/J6 covers are not yet modelled.
4. **Joint limits from a collision sweep.** J5 is likely limited to about ±100° by the cradle and
   wrist housing. This needs a sweep (Phase 10).
5. **Manufacturing drawings** for the 11 custom metal parts, with fits and tolerances. The STEP files
   exist, but the drawings do not.
6. **Motor envelopes** for `cl23_bk` (with brake), `cl17s` and `s17p` lengths are assumed.
7. **Visual design:** the design language from `inspire/` is applied (see above). Surface styling (fillets on metal parts, covers for the forearm box and wrist) is still to do.
