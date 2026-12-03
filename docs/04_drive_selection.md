# Phase 4 — Motor and Transmission Selection (preliminary)

The full per-axis comparison matrices (every compatible drive × stage, with system re-check) are in
`docs/generated/joint_sizing.md` §3 and `joint_sizing.json`. This document records the
**decision** and its reasons. Catalog data sources and status are in `config/catalog.toml`.
Datasheet research was done on 2026-12-03.

## Selected drivetrains (precision tier, decision D2 default)

| Joint | Motor | Reducer | Ratio | Cont / peak avail vs. required [Nm] | Speed [°/s] | Backlash | Brake |
|---|---|---|---|---|---|---|---|
| J1 | NEMA17 closed-loop (17HS24-2104-ME1K) | Strain-wave size 17 | 50 | 13.6 / 18.7 vs 2.5 / 9.3 | 72 | ~1′ | – |
| J2 | NEMA23 closed-loop, **short body with 24 V brake** (`cl23s_bk`, 23E1KBK20-12 class) | Strain-wave size 20 | 50 | 29.4 / 42.0 vs 26.6 / 36.7 | 72 | ~1′ | yes (brake check passes in calc) |
| J3 | NEMA17 closed-loop (17HS24-2104-ME1K) | Strain-wave size 17 | 50 | 13.6 / 18.7 vs 9.9 / 13.3 | 72 | ~1′ | D5: add brake |
| J4 | NEMA17 closed-loop | **2-stage planetary `pl42_20m` + own 2×61806 output bearings** | 20 | 7.2 / 9.9 vs 2.7 / 3.5 | 180 | ≤ 10′ | – |
| J5 | NEMA17 closed-loop, 48 mm | Strain-wave size 14 | 30 | 4.0 / 8.8 vs 2.4 / 3.1 | 120 | ~1.5′ | – |
| J6 | Pancake NEMA17 (`s17p`), inside the J6 housing | Economy planetary (PG19) | 19.2 | 1.4 / 1.8 vs 0.5 / 0.6 | 188 | ≤1° (on the tool axis, so it does not move the flange point) | – |

J1 and J3 share the same motor and reducer. Three strain-wave sizes (14/17/20) and two motor frames for the whole arm.

**Redesign update (2026-12-03):** J4 moved to a planetary cartridge and J2 to the short brake motor. The harmonic,
planetary and cycloidal comparison per axis is in [07_transmission_trade.md](07_transmission_trade.md).
All torque figures above are from the current `python -m armcalc` (2026-12-03).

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
