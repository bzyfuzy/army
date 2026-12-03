# Phase 4 — Motor and Transmission Selection (preliminary)

The full per-axis comparison matrices (every compatible drive × stage, with system re-check) are in
`docs/generated/joint_sizing.md` §3 and `joint_sizing.json`. This document records the
**decision** and its reasons. Catalog data sources and status are in `config/catalog.toml`.
Datasheet research was done on 2026-12-03.

## Selected drivetrains (precision tier, decision D2 default)

| Joint | Motor | Reducer | Ratio | Cont / peak avail vs. required [Nm] | Speed [°/s] | Backlash | Brake |
|---|---|---|---|---|---|---|---|
| J1 | NEMA17 closed-loop (17HS24-2104-ME1K) | Strain-wave size 17 | 50 | 13.6 / 18.7 vs 2.3 / 8.3 | 72 | ~1′ | – |
| J2 | NEMA23 closed-loop **with 24 V brake** (23E1KBK20-20) | Strain-wave size 20 | 50 | 33.0 / 66.5 vs 25.9 / 36.1 | 72 | ~1′ | 90 Nm hold at output (need 30) |
| J3 | NEMA17 closed-loop (17HS24-2104-ME1K) | Strain-wave size 17 | 50 | 13.6 / 18.7 vs 10.6 / 14.2 | 72 | ~1′ | D5: add brake |
| J4 | NEMA17 closed-loop | Strain-wave size 14 | 30 | 4.0 / 9.0 vs 2.8 / 3.6 | 120 | ~1.5′ | – |
| J5 | NEMA17 closed-loop, 48 mm | Strain-wave size 14 | 30 | 4.0 / 8.8 vs 2.5 / 3.2 | 120 | ~1.5′ | – |
| J6 | NEMA17 closed-loop, 48 mm | Economy planetary (PG19) | 19.2 | 3.0 / 5.0 vs 0.5 / 0.7 | 188 | ≤1° (on the tool axis, so it does not move the flange point) | – |

J1 and J3 share the same motor and reducer, and J4 and J5 share the same reducer. That gives three
strain-wave sizes and two motor frames for the whole arm.

## Why not the brief's initial candidates

| Brief candidate | Finding |
|---|---|
| BLDC servo on J1–J3 (e.g. CubeMars AK, MyActuator RMD) | Built-in planetaries are 10–15′ class. On J1–J3 at 0.5 m that alone is about 1.5–2 mm of lost motion per joint, against a 1 mm total budget. No brake option is in stock: MyActuator brakes are custom order only, and CubeMars lists none. J2's continuous 20 Nm hold becomes continuous heat. These are good parts for dynamic legged robots and a poor fit for a gravity-loaded precision arm. |
| High-ratio BLDC with brake on J2 | Meets torque (e.g. AK80-64: 48 Nm rated, $890) but has no brake and planetary backlash. |
| NEMA17 + economy planetary on wrist joints | Torque is fine, but backlash of ≤1° (60′) at a 70 mm wrist gives about 1.2 mm of lost motion per joint. Kept only for J6. |
| Bare BLDC + strain-wave (mj5208 class) | Technically the best dynamics and speed headroom. It is held as the **upgrade path** for J1/J3 if stepper speed proves short (risk table, doc 01). Its data is currently unverified. |

## Upgrade and budget variants (run `python calc/explore.py J2` to reproduce)

* **Budget tier** (D2 = budget): J1–J3 with NEMA23 + 10:1/20:1 PLE planetaries, J4–J5 with PG19/PG51.
  The cost is roughly 1/3, but lost motion is ≈ 5 mm, so repeatability is ≈ ±2.5 mm. That fails R9
  and would need R9 to be relaxed.
* **Faster tier**: integrated BLDC actuators with output-side absolute encoders (e.g. RMD-X6-60:
  20/60 Nm, 0.82 kg, EtherCAT + CAN) on J3 if a high-speed variant is wanted. Backlash must be
  confirmed first.

## Open data items before freeze

1. Choose a strain-wave vendor and replace the CSF-class assumptions with its datasheet (A1).
   **This is the top long-lead and cost item.**
2. Measure the closed-loop stepper torque-speed curve at the chosen voltage and driver (A2).
3. Confirm the RB5013 allowable moment from the THK catalog (currently a conservative 150 Nm is
   assumed, against an estimated ~670 Nm).
4. Choose the J3 brake approach (D5): a NEMA17 brake motor, or a separate spring-applied brake on
   the motor's rear shaft.
