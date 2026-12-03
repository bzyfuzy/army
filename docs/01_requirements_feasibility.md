# Phase 1 — Requirements and Feasibility

Status: **draft for review**. Numbers quoted here come from `docs/generated/joint_sizing.md`
(regenerate with `python -m armcalc` from `calc/`). If the two disagree, the generated report wins.

## 1. Baseline requirements

| ID | Requirement | Value | Verification |
|---|---|---|---|
| R1 | Kinematics | 6R articulated: J1 base yaw, J2 shoulder, J3 elbow, J4 forearm roll, J5 wrist pitch, J6 tool roll; spherical wrist (J4/J5/J6 axes intersect) | CAD, sim |
| R2 | Reach (J2 axis → flange face) | 500 mm baseline, configurable 400–550 mm without re-architecture | calc §7 |
| R3 | Rated payload | **1.0 kg everywhere in the declared envelope**, including full horizontal extension | T5, T6 |
| R4 | Tool allowance | +0.25 kg gripper/tool on top of R3, CoM 50 mm beyond flange, 20 mm radial offset | calc |
| R5 | Printed part envelope | Every printed body ≤ 100 × 100 × 100 mm (Voron 0.2: 120 × 120 × 120 mm, confirmed in the Voron-0 README) | automated CAD check |
| R6 | Construction | Hybrid: printed housings and shells; metal shafts, bearings, link spines, gears, fasteners and high-load interfaces | design review |
| R7 | Structural joints | No glue in any load path; alignment keys + steel dowels + bolts; heat-set inserts only for secondary loads | design review |
| R8 | Joint speed (output) | J1 72, J2 60, J3 72, J4 120, J5 120, J6 180 °/s | T8 |
| R9 | Repeatability target | ±0.5 mm at flange (lost-motion budget ≤ 1.0 mm) | T7 |
| R10 | Static deflection | ≤ 2.0 mm at flange, rated payload, worst pose (before compensation) | T5 |
| R11 | Fail-safe | J2 brake holds ≥ 1.5 × worst gravity torque with power off; J3 brake (D5, default yes); hardware E-stop with STO on all drives | T4, electrical review |
| R12 | Controls | Distributed drives on a field bus; MotionCore (Rust) supervisor; FK/IK/Jacobian, jerk-limited joint & Cartesian planning, gravity compensation, collision detection | Phase 9 |
| R13 | Digital twin | URDF + MJCF generated from `config/arm.toml`; ROS 2 + MuJoCo | Phase 10 |
| R14 | Service | Each joint is a module that can be removed with hand tools without disturbing the others | assembly trial |

### Interpreting "rated payload in the declared envelope"
The rated case is evaluated in the pose that maximises **every** lever at once: arm horizontal at
full reach, wrist straight, with tool allowance and CoM offsets (R4). Sizing uses
SF 1.25 on continuous (gravity hold) torque and SF 1.5 on peak (gravity + acceleration +
friction). J2 and J3 must hold this pose **indefinitely**: this is the thermal worst case.

## 2. Feasibility result

**Feasible, with conditions.** At 500 mm reach and 1 kg, every joint, link tube, bearing,
deflection and lost-motion check passes **using the drivetrains in `docs/04_drive_selection.md`**.

| Quantity | Value | Comment |
|---|---|---|
| Moving mass excl. payload | 7.4 kg | lumped model; to be audited against CAD (±10 % gate) |
| J2 worst-case gravity torque | 19.7 Nm | 6.7 Nm of it is payload + tool |
| J3 worst-case gravity torque | 7.9 Nm | |
| J1 overturning moment at base bearing | ≈ 20 Nm | crossed-roller bearing |
| Static flange deflection | 1.6 mm (limit 2.0) | 0.8 mm of it is J2 strain-wave compliance |
| Backlash lost motion | 0.43 mm (limit 1.0) | requires low-backlash reducers on J1–J5 |
| Link tube stress | SF ≥ 17 on yield | spine strength is not the limit; **stiffness and joints are** |

### Reach sensitivity (same drivetrains)

| Reach | J2 τ_g | J2 margin | Static δ | Verdict |
|---|---|---|---|---|
| 400 mm | 15.5 Nm | 1.60 | 1.0 mm | pass |
| 500 mm | 19.7 Nm | 1.27 | 1.6 mm | **baseline** |
| 550 mm | 21.9 Nm | 1.16 | 2.0 mm | at the deflection limit |
| 600 mm | 24.0 Nm | 1.06 | 2.4 mm | fails deflection; would need a size-25 J2 reducer and a stiffer upper arm |

## 3. Key findings that shape the design

1. **Joints, not links, set accuracy.** Aluminium tubes contribute about 0.4 mm of the 1.6 mm sag.
   Reducer compliance and backlash dominate. With 15′ precision planetaries on J1–J3, lost motion is
   5.0 mm, five times the budget. That is why J1–J5 use strain-wave reducers.
2. **J2 holds 20 Nm continuously.** A low-ratio BLDC actuator would carry this as continuous heat.
   A closed-loop stepper with a 50:1 strain-wave reducer and a motor-side fail-safe brake holds
   it efficiently. The brake holds 90 Nm at the output, against the 30 Nm required.
3. **Printed gears are not in the primary load path in V1.** Spec §6 requires printed gears to be
   validated under real loads, and the precision budget leaves no room for a printed reducer's
   backlash or compliance. A printed cycloidal reducer (`stage.cyc_print_15`) stays in the catalog
   as a test-gated option for later revisions.
4. **Creep, not strength, governs printed parts.** Bearing-seat pressures are 0.1–1.2 MPa, under
   PETG's assumed 3 MPa sustained allowable. Under constant gravity load, printed clamp interfaces
   still relax. Joint housings therefore clamp tubes through metal collars, and preload passes
   through metal, never through plastic alone (see `02_mechanical_architecture.md`).

## 4. Assumptions (each must be closed by a datasheet or a test)

| # | Assumption | Closes by |
|---|---|---|
| A1 | Strain-wave stage ratings and stiffness (sizes 14/17/20) follow the CSF class. Clone vendors differ. | Datasheet of the chosen vendor; T3 torque/stiffness test |
| A2 | Closed-loop stepper usable torque at speed ≈ 60–70 % of holding torque | Dyno or T3 on the chosen driver and voltage |
| A3 | Joint-housing interface compliance (printed housing ↔ tube clamp) is negligible | **Not modelled yet**: FEA in Phase 5, measured in T4 |
| A4 | Friction torques per joint (0.15–1.0 Nm) | T1 breakaway measurement |
| A5 | Coriolis and centrifugal coupling are negligible at the specified speeds | MuJoCo inverse dynamics (Phase 10) |
| A6 | Printed material sustained allowables (PETG 3, ASA 3.5, PA-CF 8 MPa) | Coupon creep test T0 |
| A7 | Lumped mass budget (housings 0.06–0.7 kg each) | CAD mass properties (Phase 7) |

## 5. Top risks

| Risk | Impact | Mitigation |
|---|---|---|
| J1 and J3 speed margins are exactly 1.0 at 600 rpm stepper speed | Speed targets missed | 48 V supply for steppers; fall back to a bare BLDC (`mj5208`) on J1/J3 |
| Strain-wave clones vary widely in quality | Backlash/stiffness budget | Buy one unit early, run T3 before buying all five |
| Printed housing creep at J2 | Drifting zero, preload loss | PA-CF for J2/J3 housings; all preload through metal; T2 endurance soak |
| MotionCore API unknown | Phase 9 schedule | HAL traits defined on our side (D3) |
