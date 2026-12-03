# BZY-ARM V1 — printable hybrid six-axis arm

1 kg rated payload · 500 mm reach (configurable) · printed parts ≤ 100 mm (Voron 0.2) · MotionCore (Rust)

**Status:** Phases 1–4 in draft. **Phase 5 CAD + industrial-design redesign:** the parametric assembly with its sculpted exterior (concept A: red ASA links, black joint pods, concealed fasteners) builds and passes every automated check. That covers interference, joint sweeps, service access, ≤ 100 mm print size, support-free skin and a mass audit against the sizing model. Parts are at L2 maturity, not yet released for manufacture. See [docs/00_project_plan.md](docs/00_project_plan.md).

## Quick start

```sh
cd calc
python -m armcalc            # writes docs/generated/joint_sizing.{md,json}; exit 1 if any check fails
python explore.py J2 J3      # rank every drivetrain option for given joints
python trade.py              # harmonic / planetary / cycloidal trade per axis -> docs/generated/transmission_trade.md
python -m unittest discover -s tests
```

Python ≥ 3.11 with the standard library only.

CAD (CadQuery, project venv):

```sh
uv venv --python 3.12 .venv && uv pip install --python .venv/Scripts/python.exe cadquery
.venv/Scripts/python.exe cad/build.py                # build, check, export to cad/out/ (STEP, STL, 3MF, GLB, BOM)
.venv/Scripts/python.exe cad/build.py --check        # checks only; --no-sweep skips joint sweeps; --concept A|B|C
.venv/Scripts/python.exe cad/render.py --concepts     # PNG renders (+ the three exterior concepts)
```

All parameters are in `config/arm.toml`, `config/catalog.toml` and `config/cad.toml` (exterior: `[skin]`).

Renders: `cad/out/render_iso.png`, `render_rear_iso.png`, `render_exploded.png`, `render_mech.png` (structure only), `render_concept_{A,B,C}.png`.

## Documents

| Doc | Phase |
|---|---|
| [00_project_plan.md](docs/00_project_plan.md) | Plan, gates, open decisions |
| [01_requirements_feasibility.md](docs/01_requirements_feasibility.md) | 1 |
| [02_mechanical_architecture.md](docs/02_mechanical_architecture.md) | 2 |
| [generated/joint_sizing.md](docs/generated/joint_sizing.md) | 3 (generated) |
| [04_drive_selection.md](docs/04_drive_selection.md) | 4 |
| [05_cad.md](docs/05_cad.md) | 5 |
| [06_industrial_design.md](docs/06_industrial_design.md) | 5: exterior concepts, design language, service, print rules |
| [07_transmission_trade.md](docs/07_transmission_trade.md) | 4/5: harmonic vs planetary vs cycloidal per axis |
| [generated/transmission_trade.md](docs/generated/transmission_trade.md) | 4 (generated) |
| [generated/cad_report.md](docs/generated/cad_report.md) | 5 (generated) |
