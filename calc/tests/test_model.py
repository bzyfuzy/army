"""Hand-checkable tests for the sizing engine.  python -m unittest discover calc/tests"""
import copy
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "calc"))
from armcalc.model import ArmModel, Drivetrain, load  # noqa: E402

ARM = load(ROOT / "config/arm.toml")
CAT = load(ROOT / "config/catalog.toml")


class TestStatics(unittest.TestCase):
    def setUp(self):
        self.m = ArmModel(copy.deepcopy(ARM), CAT)

    def test_geometry_closes(self):
        m = self.m
        self.assertAlmostEqual(m.L2 + m.L3 + m.d6, ARM["requirements"]["reach"], places=12)

    def test_j6_gravity_is_payload_times_radial_offset(self):
        r = ARM["requirements"]
        expect = 9.81 * (r["payload"] + r["tool_allowance"]) * r["payload_com_radial"]
        self.assertAlmostEqual(self.m.gravity_torque("J6"), expect, places=9)

    def test_j2_gravity_equals_hand_sum(self):
        m = self.m
        distal = [i for i in m.items if i.link not in ("shoulder", "base")]
        self.assertAlmostEqual(m.gravity_torque("J2"), 9.81 * sum(i.m * i.x for i in distal), places=9)

    def test_j2_payload_share_matches_hand_value(self):
        # payload alone: 1.25 kg * 9.81 * (0.500 + 0.050) = 6.744 Nm
        m = self.m
        p = next(i for i in m.items if i.name == "payload + tool")
        self.assertAlmostEqual(9.81 * p.m * p.x, 6.744375, places=6)

    def test_level_base_has_no_j1_gravity(self):
        arm = copy.deepcopy(ARM)
        arm["requirements"]["base_tilt_deg"] = 0.0
        self.assertAlmostEqual(ArmModel(arm, CAT).gravity_torque("J1"), 0.0, places=12)

    def test_torque_grows_with_reach(self):
        t = [self.m.with_reach(r).gravity_torque("J2") for r in (0.40, 0.50, 0.60)]
        self.assertLess(t[0], t[1])
        self.assertLess(t[1], t[2])

    def test_j4_equals_j5_plus_radial_payload_term(self):
        m, r = self.m, ARM["requirements"]
        extra = 9.81 * (r["payload"] + r["tool_allowance"]) * r["payload_com_radial"]
        self.assertAlmostEqual(m.gravity_torque("J4"), m.gravity_torque("J5") + extra, places=9)


class TestDrivetrain(unittest.TestCase):
    def _dt(self, **stage):
        drive = dict(ratio=1.0, rated_torque=1.0, peak_torque=2.0, max_speed_rpm=600.0,
                     rotor_inertia=1e-5, stiffness=100.0, backlash_arcmin=0.0, mass=1.0,
                     price_usd=1.0, frame="nema23", brake=True, brake_torque=2.0)
        s = dict(ratio=10.0, efficiency=0.8, rated_torque=1e9, peak_torque=1e9, backlash_arcmin=5.0,
                 stiffness=1e4, mass=0.5, price_usd=1.0, fits=["nema23"])
        s.update(stage)
        return Drivetrain("JX", "d", "s", drive, s)

    def test_torque_is_motor_times_ratio_times_efficiency(self):
        self.assertAlmostEqual(self._dt().cont_torque, 8.0)
        self.assertAlmostEqual(self._dt().peak_torque, 16.0)

    def test_stage_rating_caps_output(self):
        self.assertAlmostEqual(self._dt(rated_torque=5.0).cont_torque, 5.0)

    def test_speed_and_reflected_inertia(self):
        d = self._dt()
        self.assertAlmostEqual(d.speed_dps, 600 * 6 / 10)
        self.assertAlmostEqual(d.reflected_inertia, 1e-5 * 100)

    def test_series_stiffness(self):
        # motor 100 Nm/rad * 10^2 = 1e4 in series with 1e4 -> 5e3
        self.assertAlmostEqual(self._dt().stiffness, 5000.0)

    def test_brake_holding_uses_ratio_not_efficiency(self):
        self.assertAlmostEqual(self._dt().brake_hold, 2.0 * 10 * 0.9)


class TestStructure(unittest.TestCase):
    def test_tube_section_properties(self):
        m = ArmModel(copy.deepcopy(ARM), CAT)
        t = m.tube("upper_arm")
        ro, ri = 0.020, 0.018
        self.assertAlmostEqual(t["I"], math.pi / 4 * (ro**4 - ri**4), places=15)

    def test_point_load_cantilever_deflection(self):
        # With only an end shear (no moment, no self weight) delta = V L^3 / 3EI.
        arm = copy.deepcopy(ARM)
        arm["cables"]["linear_mass"] = 0.0
        arm["structure"]["upper_arm"]["shell_mass"] = 0.0
        arm["materials"]["al6061_t6"]["rho"] = 1e-9
        m = ArmModel(arm, CAT)
        tc = m.tube_check("upper_arm")
        clamp = arm["geometry"]["tube_clamp_length"]
        xe = m.L2 - clamp
        beyond = [i for i in m.items if i.link in ("forearm_rear", "forearm", "wrist", "wrist2", "tool")
                  or i.name in ("elbow housing", "J3 drivetrain")]
        V = 9.81 * sum(i.m for i in beyond)
        Me = 9.81 * sum(i.m * (i.x - xe) for i in beyond)
        EI = arm["materials"]["al6061_t6"]["E"] * tc["I"]
        L = tc["free_length"]
        self.assertAlmostEqual(tc["delta_end"], V * L**3 / (3 * EI) + Me * L**2 / (2 * EI), places=12)


class TestJ4Cantilever(unittest.TestCase):
    def test_front_bearing_reaction_is_weight_plus_moment_over_spacing(self):
        """Two-bearing shaft with an overhung load: R_front = W + M/s (statics)."""
        arm = copy.deepcopy(ARM)
        arm["joints"]["J4"]["bearing"] = "b61806"
        m = ArmModel(arm, CAT)
        s = arm["joints"]["J4"]["bearing_spacing"]
        xb = m.x3 + arm["geometry"]["j4_bearing_pos"]
        items = m.distal("J4")
        W = 9.81 * sum(i.m for i in items)
        M = 9.81 * sum(i.m * (i.x - xb) for i in items)
        dyn = arm["safety"]["structural_dyn_factor"]
        self.assertGreater(M, 0)
        self.assertAlmostEqual(m.bearing_check("J4")["P"], dyn * (W + M / s), places=9)


if __name__ == "__main__":
    unittest.main()
