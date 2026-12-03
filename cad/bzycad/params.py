"""Parameter access for the CAD build. All lengths in mm.

Reads config/arm.toml (sizing truth), config/catalog.toml (purchased parts) and
config/cad.toml (interface envelopes and print rules). Derived layout
positions are computed in layout.py, not here.
"""
from __future__ import annotations

import math
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _load(name: str) -> dict:
    with open(ROOT / "config" / name, "rb") as f:
        return tomllib.load(f)


class Params:
    def __init__(self):
        self.arm = _load("arm.toml")
        self.cat = _load("catalog.toml")
        self.cad = _load("cad.toml")
        r, g = self.arm["requirements"], self.arm["geometry"]
        self.reach = r["reach"] * 1000
        self.d6 = g["wrist_length"] * 1000
        span = self.reach - self.d6
        self.L2 = span * g["upper_arm_share"]
        self.L3 = span - self.L2
        self.H = g["base_height"] * 1000
        self.a1 = g["shoulder_offset"] * 1000
        self.upper_tube = self.arm["structure"]["upper_arm"]
        s = self.cad["structure"]
        self.s = s
        self.pt = s["plate_t"]
        self.clear = s["joint_clear"]
        self.fit = self.cad["print"]
        self.fast = self.cad["fastener"]

    # ------------------------------------------------------------------ #
    def drive(self, j: str) -> tuple[str, dict]:
        did = self.arm["joints"][j]["drive"]
        return did, self.cat["drive"][did]

    def stage(self, j: str) -> tuple[str, dict]:
        sid = self.arm["joints"][j]["stage"]
        return sid, self.cat["stage"][sid]

    def reducer(self, j: str) -> dict:
        sid, st = self.stage(j)
        key = self.cad["stage_envelope"][sid]
        red = dict(self.cad["reducer"][key])
        red["key"] = key
        red["catalog_mass"] = st["mass"]
        return red

    def motor(self, j: str) -> dict:
        did, d = self.drive(j)
        m = dict(self.cad["motor"][d["frame"]])
        m["frame"] = d["frame"]
        m["length"] = self.cad["motor_length"][did]
        m["mass"] = d["mass"]
        m["id"] = did
        return m

    def clear_d(self, bolt: str) -> float:
        return self.fast["clear"][bolt]

    def sleeve_d(self, bolt: str) -> float:
        return self.fit["sleeve_od"][bolt] + 0.1

    def head_d(self, bolt: str) -> float:
        return self.fast["head_d"][bolt]

    def density(self, material: str) -> float:
        return self.cad["density"][material]  # g/cm^3


P = Params()


def deg(a: float) -> float:
    return a * math.pi / 180.0
