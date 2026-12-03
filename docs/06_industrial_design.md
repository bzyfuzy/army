# Industrial design and mechanical redesign (V1 exterior)

Status: **concept A is selected and built as real CAD.** All automated checks pass
([generated/cad_report.md](generated/cad_report.md)). The exterior is at maturity L2; no part is released for manufacture.

This is a redesign of the existing project, not a new one. The 6-axis J1–J6 architecture is unchanged, and so are
the 1 kg / 500 mm requirement, the ≤ 100 mm print rule, the strain-wave units on J1–J3/J5, the calc engine and the
CadQuery pipeline. Every mechanical change below was re-checked by `calc/` and `cad/build.py`.

## 1. What the previous design looked like, and what was wrong with it

| Area | Previous state | Problem |
|---|---|---|
| Upper arm | Ø40 tube with 4 clamshell halves | Read as a tube with bolted-on boxes. Hub and elbow clamps exposed |
| Joints | Bell + plate + unit, separate motor-cover segments | Motors looked like external cans. Fasteners visible on every cover |
| Forearm | Open metal box with the J4 strain-wave behind the elbow | Box edges, bolts and the J4 bell all exposed |
| Wrist | Printed cradle plate with the J6 motor beside it | Open plate. Low torsional stiffness in J5 bending |
| Base | 4 chamfered quadrants with windows | Busy silhouette, many seams |
| Wiring | Channels in the upper-arm shells only | No defined wrap space at J1–J5 crossings |

## 2. Three exterior concepts (all real CAD, same mechanics)

`cad/bzycad/skin.py` builds the exterior as a separate layer (`layer="skin"`) over the unchanged
mechanical layer. The concept is one parameter: `config/cad.toml [skin] concept`, or
`build.py --concept B`. Renders: `cad/out/render_concept_{A,B,C}.png`.

| | **A: sculpted capsule** (selected) | B: faceted | C: exoskeleton |
|---|---|---|---|
| Form | Continuous red links: a waisted "bone" upper arm, capsule forearm, round joint pods with black teardrop caps | Same volumes, every soft edge a 45° chamfer | Pods and caps only. The metal structure (tube, hub, box) stays visible |
| Edges | Printable soft edge: 45° chamfer + 0.3·r fillet | Chamfer only | – |
| Exposed fasteners | None on the covers | None | Structure bolts visible |
| Print | Supports on 1 part (J6 cap) | Not yet checked in full (`--concept B`) | Fewest skin parts |
| Mass of skin | 0.60 kg (BOM) | ≈ A | Pods and base only |
| Fit to the brief ("premium, integrated links, hidden wiring") | **Best** | Good, harsher | Poor: reads as a kit |

**Selection: A.** It is the only concept that meets "integrated links, continuous transitions, minimal exposed
fasteners" in full. B stays available as a one-parameter variant for faster printing and a more technical look.
C is kept as the service and debug view.

## 3. Design language

* **Palette:** deep industrial red `(0.50, 0.05, 0.06)` for the link shells (ASA), matte black for the joint pods and
  caps, dark graphite for the service parts (skirt, plugs, rear caps, J6 cap). Natural aluminium shows only at the
  tool flange and the base plate edge.
* **Hierarchy:** one dominant red link per segment. The joint axes are marked by black drums of three
  diameters: Ø99.8 shoulder / J2, Ø98 elbow / J3, Ø88 wrist / J5.
* **Seams** are 0.6 mm panel gaps (`panel_gap`) on planes chosen for printing. They run along the link or
  around a drum, never across a sculpted face at random.
* **No decorative geometry.** Every surface encloses something that exists in the mechanical layer, and every cover
  passes the interference and sweep checks against it.

## 4. Concealed fastening and service panels

| Cover | Fixing | Service action (checked by a removal simulation) |
|---|---|---|
| Joint pods J2/J3/J5 | 3 M3 tie rods from heat-set inserts in the motor bell flange to a printed spider behind the motor (nuts in spider traps). The cap bayonets onto the spider, locked by 1 hidden M3 set screw. The rings are clamped between bell and cap. | Cap + rings slide off along the joint axis: motor and encoder connector exposed without touching the joint |
| Upper-arm shells | Ø3 dowels + M3 into inserts, inside the drums (behind the J2 plug and the J3 pod) | J2 output bolts reached through the magnetic J2 plug |
| Forearm housing | M3 into the box plates from inside, dowelled seams | Rear cap (bayonet + 1 hidden M3) comes off for the J4 motor and encoder |
| J6 cap | Bayonet + 1 hidden M3 underneath | At J5 = +90° the cap slides off along −x for the J6 motor connector |
| Base and shoulder | M3 into turntable/plate inserts, from inside before the head is fitted | – |

All 6 service paths pass the `Service access` check: the named parts translate clear of everything else.

## 5. Mechanical changes made with the redesign (with justification)

| Change | Why | Verified by |
|---|---|---|
| J4: strain-wave 14:30 → **planetary 20:1 (`pl42_20m`) cartridge with its own 2×61806 output bearings** | Cost, availability, serviceability (doc 07). The bearing nose makes the reducer a non-structural cartridge | calc J4 7.2/2.7 Nm cont; bearing P 354 N, s0 8.2; lost motion 0.61 mm (budget 1.0) |
| Forearm rear: open box → **closed torsion box** (J3 plate, top, bottom, outer side, J4 plate) | Carries the J4 cartridge reaction in torsion; hidden under the capsule | Interference + sweep checks |
| J6: printed cradle → **closed PA-CF housing** (4 mm walls) inside a J5-coaxial envelope | Closed section, stiffer in J5 bending. The spherical-wrist envelope keeps the J5 sweep clean | `Spherical wrist envelope` check, J5 sweep |
| Wrist mirrored: **J5 drive points outboard** (`wrist_side = -1`) | The inboard J5 pod hit the upper arm at J3 = +80° | J3 sweep now free to ±140° |
| Upper-arm cover widened to fit the Ø52 clamp collars; tube moved to the cover centre (`yt`) | The previous shell clashed with hub and elbow collars | Interference check |
| J3 reducer position **derived** from the cover width (was the `elbow_plate_y` parameter) | One less hand-tuned number, and the joint gap can't drift | Layout code |
| `base_height` 220 → **235 mm** | Room for the turntable + skirt under the shoulder head | `Base height` check (needs ≥ 216.9) |
| J2 motor → `cl23s_bk` (short NEMA23 with brake), hd20 input gap 22 mm | Shorter pod (the "motors too long" feedback) | calc J2 29.4/26.6 Nm cont |
| J5 limit ±120° → **±100°** | The CAD sweep finds contact between the J6 housing and the wrist column at ±108°; 8° margin | J5 sweep |
| `j4_drive_pos` 0.045 → **−0.006 m** | The CAD CoM of the J4 cartridge, which sits mostly behind J3 | `J4 drive CoM` check, ±5 mm |

## 6. Additive manufacturing rules (skin)

* Material: ASA for the red and black shells, PA-CF for structural printed parts (bells, J6 housing, spider). Walls are 2.4 mm
  (`skin.wall`), with a 1.0 mm gap to the mechanics.
* **Every printed part is ≤ 100 mm in its print orientation** (48 records, largest 99.8 mm). Long covers are split
  automatically on the planes in `skin.py` (`seg_max = 96 mm`).
* **Orientation is computed, not guessed.** For each part the build tries the 6 axis-aligned orientations and keeps the
  one with the least overhang among those that fit 100 mm. Overhang = facet area within 44° of straight down,
  ignoring the first 1 mm above the bed (engraving and edge starts that are bridged). 45° faces count as printable.
* **Support-free skin:** 48 of 49 skin parts print with < 1.5 cm² overhang. The geometry is made for this:
  45° chamfer-then-fillet edges, a 45° cone under the J3 face lip, a 34° rear flare on the forearm cap, and
  pod openings cut through the inner chamfer.
* **Documented exception:** `P-J6-CAP` (8.6 cm²). The dome is curved in two directions (the J5 × J6 cylinder
  intersection), so every orientation has a crown overhang. Use tree supports on the crown, then sand and
  paint, or order the part as MJF PA12. The build check requires this note: an undocumented
  supported skin part fails the build.
* Tolerances and inserts follow `config/cad.toml [fit]` (dowel, insert, clearance holes) as before.

## 7. Validation summary (from `cad/build.py`)

* No interference between any two parts in the home pose (> 1 mm³).
* **Single-joint sweeps over the configured limits**, with the contact angle refined to 1°: J1 ±170, J2 ±100, J3 ±140,
  J4 ±180, J5 ±100, J6 ±360. All are collision-free.
* Harness wrap chambers at J1–J5 crossings take a Ø6 bundle + 0.5 mm (smallest: 6.6 mm radial).
* Mass audit: J2 gravity torque CAD 22.2 Nm vs model 20.3 Nm (**+9.1 %**, gate ±10 %). J3 +0.4 %.

## 8. Open items

1. **J2 torque margin is thin with CAD masses.** Moving mass is 8.54 kg in CAD vs 7.23 kg in the model. With the CAD
   gravity torque, J2's continuous requirement rises to ≈ 28.9 Nm against 29.4 Nm available. Before freeze, either
   update `[structure.housings]` to the CAD masses and accept a ~2 % margin, lighten the forearm box and nose
   (pocketing), or move J2 to the 1.9 Nm NEMA23 brake motor.
2. **Mechanical end stops** are not modelled yet: hard stops at the J1/J2/J3 limits + 5°, and soft limits in MotionCore.
3. **Multi-joint collision** (combined poses, self-collision of wrist and base) belongs in the digital twin (Phase 10). The
   sweeps here are single-joint.
4. FEA of the PA-CF J6 housing and the forearm torsion box.
5. Bayonet and tie-rod details are specified in notes, not modelled as features.
