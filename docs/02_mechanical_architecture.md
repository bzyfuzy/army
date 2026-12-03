# Phase 2 — Mechanical Architecture

Status: **draft**. The visual style waits on decision D1 (the reference images were not supplied).
The topology below is driven by the calculations and does not depend on styling.

## 1. Topology

```
            J6 tool roll ── ISO 9409-1-31.5-4-M5 style flange (aluminium)
            │
   J5 ──────┤ wrist pitch (strain-wave 14, motor beside the axis in the J4 output housing)
            │  spherical wrist: J4 ⟂ J5 ⟂ J6 axes intersect at the wrist centre
   J4 ── forearm roll; drive sits at the FOREARM REAR (near the elbow) to shorten J2/J3 levers
            │  forearm spine: Ø32×2 6061-T6 tube, L3 = 200 mm
   J3 ── elbow (strain-wave 17 + brake), drive housed in the elbow module
            │  upper-arm spine: Ø40×2 6061-T6 tube, L2 = 230 mm
   J2 ── shoulder (NEMA23 + brake + strain-wave 20) in an aluminium-plate yoke
   J1 ── base yaw: strain-wave 17 + RB5013 crossed-roller output bearing
   Base: 8 mm aluminium plate, 4 × M6 to the mounting surface
```

Masses that create the largest J2 torque are placed as close to J2 as the kinematics allow. The J4
drive sits at the forearm rear, and the J2 drive rides on J1, where it costs no J2 torque.

## 2. Load-path rule (hybrid construction)

**Every primary load passes through metal.** Printed parts locate, enclose, route cables and carry
secondary loads. They never carry bearing preload or tube clamping force on their own.

| Load | Carried by | Printed part's role |
|---|---|---|
| Joint torque | Reducer → steel/aluminium output hub → bolted metal flange | Holds the reducer's stationary ring, through bolts into a metal backing ring |
| Link bending | Aluminium tube spines | Split shells around the tube for cables and covers |
| Tube ↔ joint | Aluminium split clamp collar (bought or machined), keyed to the housing by 2 × Ø4 dowels | Locates the collar and positions the dowels |
| Bearing loads | Bearings in **metal** seats on J1/J2/J3; printed seats on J4–J6 only, pressure ≤ 0.2 MPa (calc §6) | Seats on the wrist joints |
| Base overturning moment (≈ 20 Nm) | RB5013 crossed roller in an aluminium base ring → 8 mm base plate | Cosmetic base shell, 4 quadrant segments |
| Fastening | Through-bolts with nuts or metal plates (12.9 / A2-70). M3/M4 heat-set inserts only for covers and secondary parts | Insert bosses |

## 3. Segmentation under the 100 mm rule

The Voron 0.2 build volume is 120³ mm. The 100 mm cap leaves room for brims and keeps parts clear of
the bed edge, where temperature is less even. Large assemblies are split at planes that run parallel
to the dominant load, so seams are never opened by bending:

| Assembly | Envelope | Split strategy |
|---|---|---|
| Base shell | Ø ~200 mm | 4 quadrant segments with tongue-and-groove alignment keys, bolted to the base plate |
| Shoulder yoke | ~120 × 110 × 180 mm | Two 5 mm aluminium side plates form the structure. Printed parts: motor/brake cover (2 segments), reducer housing ring, cable gland block |
| J2/J3 drive modules | strain-wave 20 OD ≈ 70 mm | Printed housing ring Ø ≤ 96 mm in one piece, with a metal backing ring |
| Upper arm and forearm shells | 230 / 200 mm long | Shells split lengthwise into ≤ 100 mm long sections around the tube, clamshell halves joined by M3 screws, with spigot/socket alignment between sections |
| Wrist | ≤ 100 mm | One-piece housings |

These rules are enforced by an automatic check in Phase 5. The CAD build fails if any printed body's
bounding box exceeds 100 mm on any axis.

## 4. Materials

| Material | E (XY) | Heat | Creep | Moisture | Printability on Voron 0.2 | Use |
|---|---|---|---|---|---|---|
| PLA | ~3 GPa | Tg ~60 °C, unusable near motors | Poor | Low | Easy | **Prototypes and fit checks only** |
| PETG | ~2 GPa | Tg ~80 °C | Moderate–poor | Low | Easy, door open | Jigs, cable covers |
| ABS | ~2.2 GPa | Tg ~100 °C | Moderate | Low | Good in the enclosure | Covers, shells |
| ASA | ~2.2 GPa | Tg ~100 °C, UV-stable | Moderate | Low | Voron's native material | **Shells, covers, base segments** |
| PA (PA6/PA12) | ~1–2 GPa (wet) | High | Poor | **High** | Needs dry box | Not used structurally |
| PA-CF | ~4–8 GPa | HDT >120 °C | **Good** | Medium (dry before printing) | Hardened nozzle, dry box | **Drive housings, motor mounts, bearing carriers on J1–J5** |

Values are typical datasheet ranges for planning. The design allowables used in calc are the
conservative creep-limited assumptions in `config/arm.toml [materials]` (A6), to be replaced
with coupon data from test T0.

### Default print rules (refined per part in Phase 6)

| Part class | Material | Walls | Top/bottom | Infill | Orientation rule |
|---|---|---|---|---|---|
| Drive housings, bearing carriers | PA-CF | 6 × 0.4 mm | 6 layers | 40 % gyroid | Bore axis vertical (Z), so circular features print true and layers are not loaded in peel |
| Motor mounts | PA-CF | 5 | 5 | 40 % gyroid | Bolt-load direction in the XY plane |
| Shells, covers | ASA | 3 | 4 | 15 % gyroid | Cosmetic face up, minimal supports |
| Tolerances | — | — | — | — | Bores printed −0.10 mm and reamed. Dowel holes printed undersize and reamed. Bearing bores on wrist joints get a 0.05–0.10 mm press fit after a test print |

## 5. Next (Phase 5 entry criteria)

* Strain-wave vendor chosen (A1), so its interface drawing can drive the housing dimensions.
* D1 reference images, or acceptance of the default industrial look.
* Choice of CAD kernel. The proposal is CadQuery (Python, reads `arm.toml` directly, exports
  STEP/STL/3MF, and the bounding-box check runs in the same build). It needs
  `pip install cadquery`, which is not yet installed here.
