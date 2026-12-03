# BZY-ARM V1 — Joint Sizing Report (generated)

> Generated 2026-12-03 by `python -m armcalc` from `config/arm.toml` + `config/catalog.toml`. **Do not edit by hand** — change the parameters and regenerate.

> Catalog entries marked *unverified/assumed* must be confirmed against datasheets or test data before the design freeze (see `docs/04_drive_selection.md`).

## 1. Geometry and mass budget

| Quantity | Value |
|---|---|
| Reach J2 axis → flange [mm] | 500.00 |
| Upper arm L2 [mm] | 230.05 |
| Forearm L3 (J3 → wrist centre) [mm] | 199.95 |
| Wrist d6 (J5 → flange) [mm] | 70.00 |
| Payload + tool allowance [kg] | 1.25 |
| Payload CoM beyond flange [mm] | 50.00 |
| Robot moving mass excl. payload [kg] | 8.77 |

Lumped masses in the worst-case horizontal pose (x measured from the J2 axis):

| Item | Link | m [kg] | x [mm] | Note |
|---|---|---|---|---|
| shoulder housing | shoulder | 0.70 | 0.00 |  |
| J2 drivetrain | shoulder | 1.80 | 0.00 | cl23s_bk |
| upper-arm tube | upper | 0.15 | 115.03 |  |
| upper-arm shells | upper | 0.15 | 115.03 |  |
| elbow housing | upper | 0.52 | 230.05 |  |
| J3 drivetrain | upper | 1.20 | 220.05 | cl17 |
| J4 drivetrain | forearm_rear | 1.10 | 224.05 | cl17 |
| forearm tube | forearm | 0.10 | 330.03 |  |
| forearm shells | forearm | 0.10 | 330.03 |  |
| wrist housing | wrist | 0.30 | 430.00 |  |
| J5 drivetrain | wrist | 0.90 | 420.00 | cl17s |
| J6 cradle | wrist2 | 0.08 | 465.00 |  |
| J6 drivetrain | wrist2 | 0.37 | 460.00 | s17p |
| tool flange | tool | 0.06 | 500.00 |  |
| payload + tool | tool | 1.25 | 550.00 |  |
| harness (upper) | upper | 0.02 | 115.03 |  |
| harness (forearm) | forearm | 0.02 | 365.02 |  |

## 2. Joint torque requirements vs. selected drivetrains

Required continuous = SF_cont × (gravity + friction); required peak = SF_peak × (gravity + (J_load + J_reflected)·α + friction). SF_cont = 1.25, SF_peak = 1.5.

| Joint | Drive + stage | Ratio | τ_grav | J_load [kg·m²] | J_refl | τ_acc | Req cont | Avail cont | Margin | Req peak | Avail peak | Margin | Speed req/avail [°/s] | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| J1 | cl17 + hd17_50 | 50.00 | 1.25 | 1.02 | 0.03 | 4.39 | 2.56 | 13.60 | 5.30 | 9.66 | 18.70 | 1.94 | 72 / 72 | PASS |
| J2 | cl23s_bk + hd20_50 | 50.00 | 21.32 | 0.88 | 0.07 | 3.30 | 27.90 | 29.40 | 1.05 | 38.42 | 42.00 | 1.09 | 60 / 72 | PASS |
| J3 | cl17 + hd17_50 | 50.00 | 7.53 | 0.20 | 0.03 | 0.98 | 10.16 | 13.60 | 1.34 | 13.66 | 18.70 | 1.37 | 72 / 72 | PASS |
| J4 | cl17 + pl42_20m | 20.00 | 1.89 | 0.02 | 0.00 | 0.17 | 2.68 | 7.20 | 2.69 | 3.47 | 9.90 | 2.85 | 120 / 180 | PASS |
| J5 | cl17s + hd14_30 | 30.00 | 1.65 | 0.02 | 0.01 | 0.18 | 2.37 | 4.00 | 1.69 | 3.12 | 8.82 | 2.83 | 120 / 120 | PASS |
| J6 | s17p + pg17_19 | 19.20 | 0.25 | 0.00 | 0.00 | 0.04 | 0.49 | 1.40 | 2.84 | 0.65 | 1.82 | 2.81 | 180 / 188 | PASS |

J2 fail-safe brake: holding 54.0 Nm at output vs. required 32.0 Nm (SF 1.5 × worst gravity) → PASS

## 3. Per-axis drivetrain comparison matrix

All compatible drive × stage combinations in the catalog, evaluated with the other five joints held at their selection. *System* re-checks all joints (a heavier distal drive raises proximal torque). Sorted: passing → cheapest → lightest. Top 8 shown per joint; full data in `joint_sizing.json`.

### J1

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| cl23 | cyc_print_15 | 15.00 | 6.0/2.6 | 12.0/9.5 | 240.00 | 20.00 | 297.36 | 1.65 | 105.00 | PASS | PASS | yes | drive:unverified, stage:assumed |
| cl23s_bk | cyc_print_15 | 15.00 | 6.0/2.6 | 12.0/9.5 | 240.00 | 20.00 | 296.05 | 1.20 | 135.00 | PASS | PASS | yes | drive:unverified, stage:assumed |
| cl23 | pg23_10 | 10.00 | 10.0/2.6 | 18.2/9.5 | 360.00 | 15.00 | 2500.00 | 1.90 | 135.32 | PASS | PASS |  | drive:unverified, stage:partial |
| cl23_bk | cyc_print_15 | 15.00 | 6.0/2.6 | 12.0/9.5 | 240.00 | 20.00 | 297.36 | 1.41 | 149.56 | PASS | PASS | yes | drive:partial, stage:assumed |
| cl23s_bk | pg23_10 | 10.00 | 8.1/2.6 | 11.5/9.5 | 360.00 | 15.00 | 2307.69 | 1.45 | 165.32 | PASS | PASS |  | drive:unverified, stage:partial |
| cl17 | pl42_20m | 20.00 | 7.2/2.6 | 9.9/9.5 | 180.00 | 10.00 | 1617.98 | 1.10 | 170.78 | PASS | PASS |  | drive:partial, stage:assumed |
| cl23_bk | pg23_10 | 10.00 | 10.0/2.6 | 18.2/9.5 | 360.00 | 15.00 | 2500.00 | 1.66 | 179.88 | PASS | PASS |  | drive:partial, stage:partial |
| cl17s | hd14_50 | 50.00 | 5.4/2.6 | 13.7/9.6 | 72.00 | 1.00 | 1470.59 | 0.90 | 190.00 | PASS | PASS |  | drive:unverified, stage:unverified |

### J2

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| cl23s_bk | hd20_50 | 50.00 | 29.4/27.9 | 42.0/38.4 | 72.00 | 1.00 | 12357.41 | 1.80 | 360.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl23_bk | hd20_50 | 50.00 | 33.0/27.9 | 66.5/38.7 | 72.00 | 1.00 | 12564.43 | 2.01 | 374.56 | PASS | PASS |  | drive:partial, stage:unverified |
| s17p | none | 1.00 | 0.1/27.9 | 0.1/38.1 | 3600.00 | 0.00 | 15.00 | 0.20 | 25.00 | **FAIL** | **FAIL** |  | drive:unverified |
| cl17s | none | 1.00 | 0.3/27.9 | 0.4/38.1 | 3600.00 | 0.00 | 30.00 | 0.45 | 30.00 | **FAIL** | **FAIL** |  | drive:unverified |
| cl17 | none | 1.00 | 0.4/27.9 | 0.6/38.1 | 3600.00 | 0.00 | 40.00 | 0.55 | 40.78 | **FAIL** | **FAIL** |  | drive:partial |
| s17p | cyc_print_15 | 15.00 | 1.2/27.9 | 1.6/38.1 | 240.00 | 20.00 | 275.51 | 0.55 | 50.00 | **FAIL** | **FAIL** | yes | drive:unverified, stage:assumed |
| cl17s | cyc_print_15 | 15.00 | 3.6/27.9 | 5.0/38.1 | 240.00 | 20.00 | 287.23 | 0.80 | 55.00 | **FAIL** | **FAIL** | yes | drive:unverified, stage:assumed |
| s17p | pg17_19 | 19.20 | 1.4/27.9 | 1.8/38.1 | 187.50 | 60.00 | 284.56 | 0.37 | 58.72 | **FAIL** | **FAIL** |  | drive:unverified, stage:partial |

### J3

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| cl17s | hd17_50 | 50.00 | 10.2/10.2 | 14.3/13.6 | 72.00 | 1.00 | 6150.55 | 1.10 | 230.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl17 | hd17_50 | 50.00 | 13.6/10.2 | 18.7/13.7 | 72.00 | 1.00 | 6279.29 | 1.20 | 240.78 | PASS | PASS |  | drive:partial, stage:unverified |
| cl17s | hd20_50 | 50.00 | 10.5/10.2 | 14.7/13.6 | 72.00 | 1.00 | 11079.55 | 1.40 | 280.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl17 | hd20_50 | 50.00 | 14.0/10.2 | 19.2/13.7 | 72.00 | 1.00 | 11504.42 | 1.50 | 290.78 | PASS | PASS |  | drive:partial, stage:unverified |
| cl23s_bk | hd17_50 | 50.00 | 16.0/10.2 | 34.0/13.9 | 72.00 | 1.00 | 6525.13 | 1.50 | 310.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl23_bk | hd17_50 | 50.00 | 16.0/10.2 | 34.0/14.2 | 72.00 | 1.00 | 6582.39 | 1.71 | 324.56 | PASS | PASS |  | drive:partial, stage:unverified |
| mj5208 | hd17_50 | 50.00 | 11.9/10.2 | 34.0/14.4 | 240.00 | 1.00 | 6150.55 | 0.95 | 390.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl23s_bk | cyc_m_29 | 29.00 | 15.0/10.2 | 29.6/13.6 | 124.14 | 2.00 | 3818.39 | 1.60 | 390.00 | PASS | PASS |  | drive:unverified, stage:assumed |

### J4

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| cl17s | cyc_print_15 | 15.00 | 3.6/2.7 | 5.0/3.4 | 240.00 | 20.00 | 287.23 | 0.80 | 55.00 | PASS | PASS | yes | drive:unverified, stage:assumed |
| cl17s | pg17_19 | 19.20 | 3.0/2.7 | 5.0/3.5 | 187.50 | 60.00 | 292.08 | 0.62 | 63.72 | PASS | PASS |  | drive:unverified, stage:partial |
| cl17s | pg17_27 | 26.85 | 3.0/2.7 | 5.0/3.5 | 134.08 | 60.00 | 295.90 | 0.67 | 65.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl17 | cyc_print_15 | 15.00 | 4.8/2.7 | 6.6/3.5 | 240.00 | 20.00 | 290.32 | 0.90 | 65.78 | PASS | PASS | yes | drive:partial, stage:assumed |
| cl17 | pg17_19 | 19.20 | 3.0/2.7 | 5.0/3.5 | 187.50 | 60.00 | 294.02 | 0.72 | 74.50 | PASS | PASS |  | drive:partial, stage:partial |
| cl17 | pg17_27 | 26.85 | 3.0/2.7 | 5.0/3.5 | 134.08 | 60.00 | 296.91 | 0.77 | 75.78 | PASS | PASS |  | drive:partial, stage:unverified |
| cl17s | pl42_10e | 10.00 | 2.7/2.7 | 3.8/3.4 | 360.00 | 15.00 | 857.14 | 0.80 | 85.00 | PASS | PASS |  | drive:unverified, stage:assumed |
| cl17 | pl42_10e | 10.00 | 3.6/2.7 | 5.0/3.4 | 360.00 | 15.00 | 923.08 | 0.90 | 95.78 | PASS | PASS |  | drive:partial, stage:assumed |

### J5

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| cl17s | cyc_print_15 | 15.00 | 3.6/2.4 | 5.0/3.1 | 240.00 | 20.00 | 287.23 | 0.80 | 55.00 | PASS | PASS | yes | drive:unverified, stage:assumed |
| cl17s | pg17_19 | 19.20 | 3.0/2.4 | 5.0/3.1 | 187.50 | 60.00 | 292.08 | 0.62 | 63.72 | PASS | PASS |  | drive:unverified, stage:partial |
| cl17s | pg17_27 | 26.85 | 3.0/2.4 | 5.0/3.1 | 134.08 | 60.00 | 295.90 | 0.67 | 65.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| cl17 | cyc_print_15 | 15.00 | 4.8/2.4 | 6.6/3.1 | 240.00 | 20.00 | 290.32 | 0.90 | 65.78 | PASS | PASS | yes | drive:partial, stage:assumed |
| cl17 | pg17_19 | 19.20 | 3.0/2.4 | 5.0/3.1 | 187.50 | 60.00 | 294.02 | 0.72 | 74.50 | PASS | PASS |  | drive:partial, stage:partial |
| cl17 | pg17_27 | 26.85 | 3.0/2.4 | 5.0/3.1 | 134.08 | 60.00 | 296.91 | 0.77 | 75.78 | PASS | PASS |  | drive:partial, stage:unverified |
| cl17s | pl42_10e | 10.00 | 2.7/2.4 | 3.8/3.1 | 360.00 | 15.00 | 857.14 | 0.80 | 85.00 | PASS | PASS |  | drive:unverified, stage:assumed |
| cl17 | pl42_10e | 10.00 | 3.6/2.4 | 5.0/3.1 | 360.00 | 15.00 | 923.08 | 0.90 | 95.78 | PASS | PASS |  | drive:partial, stage:assumed |

### J6

| Drive | Stage | Ratio | Cont avail/req | Peak avail/req | Speed [°/s] | Backlash [′] | k [Nm/rad] | Mass [kg] | Price [$] | Joint | System | Printed | Data |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s17p | cyc_print_15 | 15.00 | 1.2/0.5 | 1.6/0.6 | 240.00 | 20.00 | 275.51 | 0.55 | 50.00 | PASS | PASS | yes | drive:unverified, stage:assumed |
| s17p | pg17_19 | 19.20 | 1.4/0.5 | 1.8/0.6 | 187.50 | 60.00 | 284.56 | 0.37 | 58.72 | PASS | PASS |  | drive:unverified, stage:partial |
| cl17s | pg17_19 | 19.20 | 3.0/0.5 | 5.0/0.7 | 187.50 | 60.00 | 292.08 | 0.62 | 63.72 | PASS | PASS |  | drive:unverified, stage:partial |
| s17p | pl42_10e | 10.00 | 0.9/0.5 | 1.2/0.6 | 360.00 | 15.00 | 666.67 | 0.55 | 80.00 | PASS | PASS |  | drive:unverified, stage:assumed |
| mj5208 | belt_htd5m_3 | 3.00 | 1.0/0.5 | 2.8/0.6 | 4000.00 | 6.00 | 228.81 | 0.55 | 230.00 | PASS | PASS |  | drive:unverified, stage:assumed |
| ak60_6 | none | 6.00 | 3.0/0.5 | 9.0/0.6 | 1380.00 | 18.00 | 1500.00 | 0.36 | 300.00 | PASS | PASS |  | drive:unverified |
| mj5208 | hd11_50 | 50.00 | 3.5/0.5 | 8.9/3.0 | 240.00 | 1.00 | 791.56 | 0.45 | 330.00 | PASS | PASS |  | drive:unverified, stage:unverified |
| mj5208 | hd11_30 | 30.00 | 2.2/0.5 | 5.0/1.5 | 400.00 | 1.50 | 682.31 | 0.45 | 330.00 | PASS | PASS |  | drive:unverified, stage:unverified |

## 4. Link tubes (metal spine)

Root bending stress includes dynamic factor 2.0; required yield SF ≥ 3.0.

| Link | Tube OD×t [mm] | Free length [mm] | M_root [Nm] | σ [MPa] | SF yield | End δ [mm] | End θ [mrad] | → flange [mm] |
|---|---|---|---|---|---|---|---|---|
| upper_arm | 40×2.0 | 170.05 | 19.39 | 17.94 | 15.38 | 0.08 | 0.81 | 0.32 |
| forearm | 32×2.0 | 139.95 | 6.60 | 9.92 | 27.83 | 0.03 | 0.43 | 0.08 |

## 5. Flange deflection and lost-motion budget (rated payload, worst pose)

| Contribution | mm |
|---|---|
| J2 joint compliance | 0.86 |
| J3 joint compliance | 0.32 |
| J5 joint compliance | 0.09 |
| upper_arm tube bending | 0.32 |
| forearm tube bending | 0.08 |
| **Static total** | 1.68 |
| Limit | 2.00 |

Static sag is largely repeatable and is removed by gravity compensation + a payload-aware stiffness model in MotionCore; lost motion (backlash) is not.

| Joint | Backlash [′] | Lever [mm] | Lost motion [mm] |
|---|---|---|---|
| J1 | 1.00 | 530.00 | 0.15 |
| J2 | 1.00 | 500.00 | 0.15 |
| J3 | 1.00 | 269.95 | 0.08 |
| J4 | 10.00 | 70.00 | 0.20 |
| J5 | 1.50 | 70.00 | 0.03 |
| J6 | 60.00 | 0.00 | 0.00 |
| **Total (worst-case sum)** |  |  | 0.61 |
| Limit |  |  | 1.00 |

## 6. Joint bearings and shafts

| Joint | Bearing | P eq [N] | L10h [h] | s0 | Seat p [MPa] | PETG seat | PA-CF seat | Result |
|---|---|---|---|---|---|---|---|---|
| J1 | Unit 17 integrated crossed-roller output bearing | 1727.00 | 2.91e+05 | 5.67 | 1.96 | PASS | PASS | PASS |
| J2 | Unit 20 integrated crossed-roller output bearing | 93.00 | 2.04e+10 | 163.44 | 0.09 | PASS | PASS | PASS |
| J3 | Unit 17 integrated crossed-roller output bearing | 63.03 | 1.80e+10 | 155.48 | 0.07 | PASS | PASS | PASS |
| J4 | 61806-2RS thin-section deep groove | 364.65 | 6.22e+06 | 7.95 | 1.24 | PASS | PASS | PASS |
| J5 | Unit 14 integrated crossed-roller output bearing | 25.90 | 1.13e+11 | 235.54 | 0.04 | PASS | PASS | PASS |
| J6 | 6001-2RS deep groove | 19.28 | 8.17e+10 | 122.95 | 0.09 | PASS | PASS | PASS |

J1 overturning moment at base bearing (static): 23.9 Nm.

| Joint | Design torque [Nm] | Bending [Nm] | Min solid C45 shaft [mm] |
|---|---|---|---|
| J1 | 18.70 | 2.60 | 11.93 |
| J2 | 42.00 | 1.86 | 15.58 |
| J3 | 18.70 | 1.26 | 11.90 |
| J4 | 9.90 | 0.94 | 9.63 |
| J5 | 8.82 | 0.52 | 9.26 |
| J6 | 1.82 | 0.39 | 5.51 |

## 7. Reach sensitivity (same drivetrains)

| Reach [mm] | J2 τ_g [Nm] | J2 cont margin | J3 τ_g [Nm] | J3 cont margin | Static δ [mm] | Lost motion [mm] | All joints |
|---|---|---|---|---|---|---|---|
| 400.00 | 16.58 | 1.34 | 6.11 | 1.62 | 1.02 | 0.54 | PASS |
| 450.00 | 18.94 | 1.18 | 6.82 | 1.47 | 1.32 | 0.58 | PASS |
| 500.00 | 21.32 | 1.05 | 7.53 | 1.34 | 1.68 | 0.61 | PASS |
| 550.00 | 23.71 | 0.95 | 8.24 | 1.23 | 2.09 | 0.65 | **FAIL** |
| 600.00 | 26.12 | 0.87 | 8.96 | 1.14 | 2.57 | 0.68 | **FAIL** |

## 8. Verdict

| Check | Result |
|---|---|
| joints | PASS |
| tubes | PASS |
| deflection | PASS |
| lost_motion | PASS |
| bearings | PASS |

**Overall: PASS**
