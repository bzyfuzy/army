# BZY-ARM V1 — printable hybrid six-axis arm

1 kg rated payload · 500 mm reach (configurable) · printed parts ≤ 100 mm (Voron 0.2) · MotionCore (Rust)

**Status:** Phases 1–4 in draft. **Phase 5 CAD:** the parametric assembly builds and passes its automated checks. Parts are at L2 maturity, not yet released for manufacture. See [docs/00_project_plan.md](docs/00_project_plan.md).

## Quick start

```sh
cd calc
python -m armcalc            # writes docs/generated/joint_sizing.{md,json}; exit 1 if any check fails
python explore.py J2 J3      # rank every drivetrain option for given joints
python -m unittest discover -s tests
```

Python ≥ 3.11 with the standard library only.

CAD (CadQuery, project venv):

```sh
uv venv --python 3.12 .venv && uv pip install --python .venv/Scripts/python.exe cadquery
.venv/Scripts/python.exe cad/build.py     # build, check, export to cad/out/
.venv/Scripts/python.exe cad/render.py    # PNG renders
```

All parameters are in `config/arm.toml`, `config/catalog.toml` and `config/cad.toml`.

## Documents

| Doc | Phase |
|---|---|
| [00_project_plan.md](docs/00_project_plan.md) | Plan, gates, open decisions |
| [01_requirements_feasibility.md](docs/01_requirements_feasibility.md) | 1 |
| [02_mechanical_architecture.md](docs/02_mechanical_architecture.md) | 2 |
| [generated/joint_sizing.md](docs/generated/joint_sizing.md) | 3 (generated) |
| [04_drive_selection.md](docs/04_drive_selection.md) | 4 |
| [05_cad.md](docs/05_cad.md) | 5 |
| [generated/cad_report.md](docs/generated/cad_report.md) | 5 (generated) |
