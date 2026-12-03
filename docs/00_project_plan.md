# BZY-ARM V1 — Project Plan and Status

Six-axis, 1 kg / 500 mm printed-hybrid robotic arm. Printed parts ≤ 100 × 100 × 100 mm (Voron 0.2).

## Ground rules

1. **No STL before the calculations it depends on.** Every printed part traces back to a
   parameter in `config/arm.toml` and a check in `calc/` (or a documented assumption).
2. **One source of truth.** `config/arm.toml` (geometry, masses, limits, safety factors) and
   `config/catalog.toml` (purchased components) drive sizing, CAD, URDF/MJCF and MotionCore config.
3. **Catalog status is explicit.** Each purchased-part value is marked `verified`, `unverified` or
   `assumed`. Nothing marked `unverified` can be in a frozen BOM.
4. **Printed load paths are test-gated.** A printed part that carries joint torque or bearing load
   is released only after the coupon and endurance tests in `docs/05_test_plan.md`.
5. **Nothing is called production-ready** until the Phase 12 validation report says so.

## Phases

| # | Phase | Deliverables | Gate to exit | Status |
|---|---|---|---|---|
| 1 | Requirements & feasibility | `01_requirements_feasibility.md` | Requirements baselined; feasibility shown by calculation | **Draft done** |
| 2 | Mechanical architecture | `02_mechanical_architecture.md` | Topology, segmentation strategy, material choice agreed | **Draft done** |
| 3 | Joint torque calculations | `calc/armcalc`, `generated/joint_sizing.md` | All joints pass with verified data | **Engine done; needs verified data** |
| 4 | Motor & gearbox selection | `04_drive_selection.md`, catalog | Selection frozen; long-lead parts ordered | In progress |
| 5 | Parametric CAD | `cad/` (CadQuery, driven by arm.toml), `05_cad.md` | Every printed body ≤ 100 mm, checked automatically | **Assembly + industrial-design exterior (concept A, docs 06/07) build; all checks pass incl. sweeps + service access; L2 maturity, vendor data + FEA pending** |
| 6 | Printable modules | STEP/STL/3MF per part, print sheets | Coupons + T1/T2 pass for printed load paths | Not started |
| 7 | Complete assembly | Assembly + exploded views, drawings, BOM | Interference check; mass audit vs. model ±10 % | Not started |
| 8 | Electronics | Schematics, harness, power/E-stop design | Safety chain reviewed; bench power-up | Not started |
| 9 | MotionCore integration | Rust HAL, joint drivers, kinematics, planner | Hardware-in-loop on single joint | Blocked: needs MotionCore repo/API |
| 10 | Digital twin | URDF + MJCF generated from arm.toml; ROS 2 bringup; multi-joint / self-collision | MuJoCo inverse-dynamics torques ≤ sized torques | Not started |
| 11 | Prototype manufacture | Printed + purchased parts, assembled joints | Joint-level tests T1–T4 pass | Not started |
| 12 | Validation & docs | Test reports, final docs | T5–T8 pass at rated payload | Not started |

## Open decisions (owner: project lead)

| ID | Decision | Why it matters | Default if not decided |
|---|---|---|---|
| D1 | Reference images for the visual design | **Resolved:** `inspire/` supplied; layout + design language adopted (docs/05_cad.md) | — |
| D2 | Precision tier: strain-wave on J1–J5 vs. budget planetary/belt | ~±0.3 mm vs. ~±2.5 mm repeatability; drivetrain cost ~3× | Strain-wave (meets the precision requirement) |
| D3 | MotionCore source/API access | Phase 9 cannot start without it | Define HAL traits here, adapt later |
| D4 | Bus: CAN-FD vs. EtherCAT | Driver choice, cost, cycle time | CAN-FD 1/5 Mbit (see `03_electronics_architecture.md` when written) |
| D5 | J3 brake | Gravity holding on power loss at the elbow | Brake on J3 required (safety default) |
| D6 | J2 margin with CAD masses (~2 %) | J2 continuous torque vs the real arm | Lighten forearm box/nose; else 1.9 Nm NEMA23 brake motor (doc 06 §8) |

## Repository layout

```
config/arm.toml          master parameters
config/catalog.toml      purchased components + status
calc/armcalc/            sizing engine (python -m armcalc, stdlib only)
calc/tests/              hand-checked unit tests
calc/explore.py          per-joint drivetrain explorer
docs/                    engineering documents (numbered by phase)
docs/generated/          generated reports, never hand-edited
config/cad.toml          CAD interface envelopes, fits, print rules
cad/bzycad/  cad/build.py  cad/render.py   parametric CAD (phase 5): mechanical layer + skin.py exterior
calc/trade.py            transmission technology trade per axis
cad/out/                 generated STEP/STL/3MF, assemblies, BOM (do not edit)
sim/  firmware/          (phases 10, 9)
```
