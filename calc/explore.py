"""List passing drivetrain options per joint, sorted by backlash then mass.

python calc/explore.py [J2 J3 ...]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from armcalc.model import ArmModel, JOINTS, load  # noqa: E402
from armcalc.report import comparison_matrix  # noqa: E402

root = Path(__file__).resolve().parents[1]
m = ArmModel(load(root / "config/arm.toml"), load(root / "config/catalog.toml"))
for j in sys.argv[1:] or JOINTS:
    rows = [x for x in comparison_matrix(m, j)]
    print(f"{j}: {sum(x['r']['ok'] for x in rows)}/{len(rows)} combos pass")
    for x in sorted(rows, key=lambda x: (not x["r"]["ok"], x["r"]["backlash_arcmin"], x["r"]["mass"]))[:7]:
        r = x["r"]
        fails = ",".join(k for k, v in r["checks"].items() if not v) or "ok"
        print(f"   {x['drive']:8s}+{x['stage']:13s} cont {r['avail_cont']:5.1f}/{r['req_cont']:5.1f} "
              f"peak {r['avail_peak']:5.1f}/{r['req_peak']:5.1f} spd {r['avail_speed']:5.0f}/{r['req_speed']:3.0f} "
              f"bl {r['backlash_arcmin']:5.1f}' k {r['stiffness']:6.0f} m {r['mass']:.2f} ${r['price']:.0f} "
              f"{fails} sys={'ok' if x['system_ok'] else 'x'}")
