# Transmission trade study: harmonic vs planetary vs cycloidal, per axis

The numbers come from `python calc/trade.py`, which writes
[generated/transmission_trade.md](generated/transmission_trade.md). For each joint and technology it takes the best
catalog option and re-runs the **whole-arm** sizing with that option swapped in: torque, speed, brake,
deflection and lost motion, including the effect of its mass on the other joints. This document records the
qualitative comparison and the decision. Catalog values for planetary and cycloidal stages are class values
(`status = "assumed"`) until a vendor is chosen.

## 1. Technologies (qualitative)

| Criterion | Harmonic (strain-wave unit) | Planetary | Cycloidal |
|---|---|---|---|
| Ratio per stage | 30–160 | 3–10 (20–100 with 2–3 stages) | 10–120 |
| Backlash | ≈ 0 (≤ 1′ lost motion) | precision ≤ 3′, low-backlash 8–10′, economy 15–60′ | 1–2′ machined; ≥ 20′ printed |
| Torsional stiffness | Medium, non-linear at low load | High | Very high |
| Efficiency | 65–80 %, poor at low temperature and low load | 90–97 % | 80–90 % |
| Shock / overload | Flexspline fatigue: keep the peak inside the catalog value | Good | Very good |
| Output bearing | Integrated crossed roller (units) | Usually needs its own | Integrated, in good units |
| Mass at a given torque | Lowest | Medium (long axially) | Medium–high |
| Cost (this torque class) | $190–360 | $55–350 | $280–360 |
| Availability | Several Chinese CSF/SHF-compatible vendors | Very wide (NEMA17/23 PLE) | Few at this size |
| Serviceability | Unit replaced as a whole | Cartridge, easy | Unit replaced as a whole |
| Manufacturing complexity in this project | None (bought) | None (bought) | High if printed or self-made |

**Printed flexsplines are not considered.** A flexspline is a fatigue part, and no FDM material has documented
endurance data for it (the brief agrees). A printed cycloidal is evaluated (`cyc_print_15`) and loses on lost motion
everywhere except J4–J6.

## 2. Per-axis result (from the generated table)

| Joint | Harmonic | Planetary | Cycloidal | **Decision** |
|---|---|---|---|---|
| J1 | passes | **fails**: a NEMA17 at 10:1 can't reach the 9.3 Nm peak; economy/20:1 options exceed the lost-motion budget (2.0–2.8 mm) | machined passes | **Harmonic** size 17 (as before). The brief's planetary candidate for J1 is rejected: at 500 mm, 10′ at J1 alone is about 1.5 mm |
| J2 | passes | fails (torque, brake, deflection) | fails | **Harmonic** size 20, 50:1 with `cl23s_bk` |
| J3 | passes | fails (torque/deflection; economy fails lost motion) | machined passes at +0.95 kg | **Harmonic** size 17. Cycloidal costs mass at the elbow and more money |
| J4 | passes | **all classes pass** | passes | **Planetary `pl42_20m` (20:1, ≤ 10′) cartridge + own 2×61806 bearings** |
| J5 | passes | passes | passes | **Harmonic** size 14 (kept) |
| J6 | passes | passes | – | **Economy planetary PG19** (kept) |

## 3. Reasons for the two non-obvious decisions

**J4 → planetary 20:1.**
- *Cost and availability:* a NEMA17 PLE is about $130 against $190 for a size-14 strain-wave, and is stocked by many vendors.
- *Serviceability:* the cartridge (motor + gearbox) comes out of the rear of the forearm box behind the service cap
  without disturbing the output bearings. The bearings sit in a separate nose (`M-J4-NOSE`), so the gearbox carries
  no forearm moment. Cantilever check: R_front = W + M/s gives P = 354 N and s0 = 8.2 on the 61806 pair.
- *Why 20:1 rather than 10:1:* at 10:1 the continuous margin is 2.8 vs 2.7 Nm (3 %). At 20:1 it is 7.2 vs 2.7 Nm.
- *Lost motion:* J4's 10′ acts at the wrist radius, not over the full reach. The arm total stays at **0.61 mm** of the
  1.0 mm budget.

**J5 stays harmonic.** Planetary would pass on torque. But the wrist is one-sided: J6 hangs off the J5 output, so the
unit's integrated crossed-roller bearing carries that moment with no extra bearing housing, which keeps the spherical-wrist
envelope (R5s = 40 mm) achievable. It also keeps the lost-motion budget free for J4.

## 4. Mixed motor technologies

The arm stays on closed-loop steppers. They give holding torque without heat at J2, an integrated encoder, and a
single 48 V driver family. The cost trade is documented in doc 04. To avoid oversized motor housings, the redesign uses:

* the short NEMA23 + brake on J2 (`cl23s_bk`), with the input gap reduced to 22 mm;
* a pancake NEMA17 on J6 inside the wrist housing;
* all motors inside pods whose caps come off along the joint axis. The encoder connector is at the cap and the motor
  rear face sits in the pod air volume. Thermal limits are still to be checked on the bench (risk A2).

The bare-BLDC + strain-wave option (`mj5208`) stays the upgrade path for J1/J3 (doc 04).
