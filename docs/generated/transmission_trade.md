# Transmission trade study (generated)

> Generated 2026-12-03 by `python calc/trade.py` from `config/arm.toml` + `config/catalog.toml`. Do not edit by hand. Decision and qualitative criteria: `docs/07_transmission_trade.md`.

Baseline (arm.toml selection): lost motion **0.61 mm** (budget 1.0), static flange deflection **1.61 mm** (limit 2.0); system PASS.

Each row: the best option of that technology for the joint, with the other joints unchanged. *Lost motion* is the whole-arm total if this option were selected.

## J1 — selected: `cl17` + `hd17_50`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `cl17s` + `hd14_50` | 50 | 5.4 / 2.5 | 13.7 / 9.3 | 72 / 72 | 1.0 | 0.65 | 0.90 | 190 | 0.61 | unverified | passes |
| planetary (precision <=3') | `s17p` + `pl42_10p` | 10 | 0.9 / 2.5 | 1.2 / 9.1 | 360 / 72 | 3.0 | 0.95 | 0.75 | 345 | 0.92 | assumed | fails: continuous, peak |
| planetary (low-backlash <=10') | `cl17` + `pl42_20m` | 20 | 7.2 / 2.5 | 9.9 / 9.2 | 180 / 72 | 10.0 | 0.90 | 1.10 | 171 | 2.00 | assumed | fails: lost motion |
| planetary (economy) | `cl23` + `pg23_10` | 10 | 10.0 / 2.5 | 18.2 / 9.2 | 360 / 72 | 15.0 | 0.96 | 1.90 | 135 | 2.77 | partial | fails: lost motion |
| cycloidal (machined) | `cl17s` + `cyc_m_29` | 29 | 7.4 / 2.5 | 10.4 / 9.2 | 124 / 72 | 2.0 | 0.85 | 1.20 | 310 | 0.77 | assumed | passes |
| cycloidal (printed) | `cl23` + `cyc_print_15` | 15 | 6.0 / 2.5 | 12.0 / 9.2 | 240 / 72 | 20.0 | 0.80 | 1.65 | 105 | 3.54 | assumed | fails: lost motion |

## J2 — selected: `cl23s_bk` + `hd20_50`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `cl23s_bk` + `hd20_50` **(selected)** | 50 | 29.4 / 26.6 | 42.0 / 36.7 | 72 / 60 | 1.0 | 0.70 | 1.80 | 360 | 0.61 | unverified | passes |
| planetary (precision <=3') | `s17p` + `pl42_10p` | 10 | 0.9 / 26.6 | 1.2 / 36.4 | 360 / 60 | 3.0 | 0.95 | 0.75 | 345 | 0.90 | assumed | fails: continuous, peak, brake, deflection |
| planetary (low-backlash <=10') | `s17p` + `pl42_10m` | 10 | 0.9 / 26.6 | 1.2 / 36.4 | 360 / 60 | 8.0 | 0.94 | 0.65 | 135 | 1.63 | assumed | fails: continuous, peak, brake, deflection, lost motion |
| planetary (economy) | `s17p` + `pg17_19` | 19 | 1.4 / 26.6 | 1.8 / 36.4 | 188 / 60 | 60.0 | 0.73 | 0.37 | 59 | 9.19 | partial | fails: continuous, peak, brake, deflection, lost motion |
| cycloidal (machined) | `s17p` + `cyc_m_29` | 29 | 2.5 / 26.6 | 3.2 / 36.4 | 124 / 60 | 2.0 | 0.85 | 0.95 | 305 | 0.76 | assumed | fails: continuous, peak, brake, deflection |
| cycloidal (printed) | `s17p` + `cyc_print_15` | 15 | 1.2 / 26.6 | 1.6 / 36.4 | 240 / 60 | 20.0 | 0.80 | 0.55 | 50 | 3.38 | assumed | fails: continuous, peak, brake, deflection, lost motion |

## J3 — selected: `cl17` + `hd17_50`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `cl17s` + `hd17_50` | 50 | 10.2 / 9.9 | 14.3 / 13.2 | 72 / 72 | 1.0 | 0.68 | 1.10 | 230 | 0.61 | unverified | passes |
| planetary (precision <=3') | `s17p` + `pl42_10p` | 10 | 0.9 / 9.9 | 1.2 / 13.1 | 360 / 72 | 3.0 | 0.95 | 0.75 | 345 | 0.77 | assumed | fails: continuous, peak, deflection |
| planetary (low-backlash <=10') | `s17p` + `pl42_10m` | 10 | 0.9 / 9.9 | 1.2 / 13.1 | 360 / 72 | 8.0 | 0.94 | 0.65 | 135 | 1.16 | assumed | fails: continuous, peak, deflection, lost motion |
| planetary (economy) | `cl23` + `pg23_10` | 10 | 10.0 / 9.9 | 18.2 / 13.1 | 360 / 72 | 15.0 | 0.96 | 1.90 | 135 | 1.71 | partial | fails: deflection, lost motion |
| cycloidal (machined) | `cl23` + `cyc_m_29` | 29 | 15.0 / 9.9 | 30.0 / 13.3 | 124 / 72 | 2.0 | 0.85 | 2.05 | 360 | 0.69 | assumed | passes |
| cycloidal (printed) | `s17p` + `cyc_print_15` | 15 | 1.2 / 9.9 | 1.6 / 13.1 | 240 / 72 | 20.0 | 0.80 | 0.55 | 50 | 2.10 | assumed | fails: continuous, peak, deflection, lost motion |

## J4 — selected: `cl17` + `pl42_20m`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `cl17s` + `hd14_30` | 30 | 4.0 / 2.7 | 8.8 / 3.5 | 120 / 120 | 1.5 | 0.70 | 0.90 | 190 | 0.44 | unverified | passes |
| planetary (precision <=3') | `cl17s` + `pl42_10p` | 10 | 2.8 / 2.7 | 4.0 / 3.4 | 360 / 120 | 3.0 | 0.95 | 1.00 | 350 | 0.47 | assumed | passes |
| planetary (low-backlash <=10') | `cl17s` + `pl42_10m` | 10 | 2.8 / 2.7 | 3.9 / 3.4 | 360 / 120 | 8.0 | 0.94 | 0.90 | 140 | 0.57 | assumed | passes |
| planetary (economy) | `cl17s` + `pl42_10e` | 10 | 2.7 / 2.7 | 3.8 / 3.4 | 360 / 120 | 15.0 | 0.90 | 0.80 | 85 | 0.71 | assumed | passes |
| cycloidal (machined) | `cl17s` + `cyc_m_29` | 29 | 7.4 / 2.7 | 10.4 / 3.5 | 124 / 120 | 2.0 | 0.85 | 1.20 | 310 | 0.45 | assumed | passes |
| cycloidal (printed) | `cl17s` + `cyc_print_15` | 15 | 3.6 / 2.7 | 5.0 / 3.4 | 240 / 120 | 20.0 | 0.80 | 0.80 | 55 | 0.82 | assumed | passes |

## J5 — selected: `cl17s` + `hd14_30`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `cl17s` + `hd14_30` **(selected)** | 30 | 4.0 / 2.4 | 8.8 / 3.1 | 120 / 120 | 1.5 | 0.70 | 0.90 | 190 | 0.61 | unverified | passes |
| planetary (precision <=3') | `cl17s` + `pl42_10p` | 10 | 2.8 / 2.4 | 4.0 / 3.1 | 360 / 120 | 3.0 | 0.95 | 1.00 | 350 | 0.64 | assumed | passes |
| planetary (low-backlash <=10') | `cl17s` + `pl42_10m` | 10 | 2.8 / 2.4 | 3.9 / 3.1 | 360 / 120 | 8.0 | 0.94 | 0.90 | 140 | 0.74 | assumed | passes |
| planetary (economy) | `cl17s` + `pl42_10e` | 10 | 2.7 / 2.4 | 3.8 / 3.1 | 360 / 120 | 15.0 | 0.90 | 0.80 | 85 | 0.89 | assumed | passes |
| cycloidal (machined) | `s17p` + `cyc_m_29` | 29 | 2.5 / 2.4 | 3.2 / 3.1 | 124 / 120 | 2.0 | 0.85 | 0.95 | 305 | 0.62 | assumed | passes |
| cycloidal (printed) | `cl17s` + `cyc_print_15` | 15 | 3.6 / 2.4 | 5.0 / 3.1 | 240 / 120 | 20.0 | 0.80 | 0.80 | 55 | 0.99 | assumed | passes |

## J6 — selected: `s17p` + `pg17_19`

| Technology | Best option | Ratio | Cont avail/req [Nm] | Peak avail/req [Nm] | Speed [°/s] | Backlash ['] | η | Mass [kg] | Cost [$] | Lost motion [mm] | Data | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| harmonic | `mj5208` + `hd11_50` | 50 | 3.5 / 0.5 | 8.9 / 3.0 | 240 / 180 | 1.0 | 0.60 | 0.45 | 330 | 0.61 | unverified | passes |
| planetary (precision <=3') | `s17p` + `pl42_10p` | 10 | 0.9 / 0.5 | 1.2 / 0.6 | 360 / 180 | 3.0 | 0.95 | 0.75 | 345 | 0.61 | assumed | passes |
| planetary (low-backlash <=10') | `s17p` + `pl42_10m` | 10 | 0.9 / 0.5 | 1.2 / 0.6 | 360 / 180 | 8.0 | 0.94 | 0.65 | 135 | 0.61 | assumed | passes |
| planetary (economy) | `s17p` + `pg17_19` **(selected)** | 19 | 1.4 / 0.5 | 1.8 / 0.6 | 188 / 180 | 60.0 | 0.73 | 0.37 | 59 | 0.61 | partial | passes |
| cycloidal (machined) | `mj5208` + `cyc_m_29` | 29 | 8.6 / 0.5 | 24.6 / 1.4 | 414 / 180 | 2.0 | 0.85 | 1.05 | 470 | 0.61 | assumed | fails: overloads other joints (added mass) |
| cycloidal (printed) | `s17p` + `cyc_print_15` | 15 | 1.2 / 0.5 | 1.6 / 0.6 | 240 / 180 | 20.0 | 0.80 | 0.55 | 50 | 0.61 | assumed | passes |
