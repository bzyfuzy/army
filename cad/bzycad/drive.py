"""Coaxial joint drive module: motor -> printed bell -> structure plate -> strain-wave unit.

Local frame: +Z is the joint axis pointing from the OUTPUT toward the MOTOR.
z = 0 is the output-disc face (the rotating side mounts at z < 0).

    z: 0 .. proj               rotating output disc (unit)
       proj .. z_fix           unit body (fixed ring), z_fix = proj + len
       z_fix .. z_fix+pt       structure plate (metal, or printed on the wrist)
       z_fix+pt .. z_motor     printed bell (z_motor = z_fix + input_gap)
       z_motor .. +mlen        motor (incl. encoder/brake)

Fixed-side load path: bolt head on bell -> steel compression sleeve in the
bell -> plate -> threads in the unit's fixed ring. The printed bell is clamped
only through steel sleeves, so its creep cannot relax bolt preload.
"""
from __future__ import annotations

import math

import cadquery as cq

from .geom import Fastener, box, circle_pts, cyl, frame, holes_z, placed, tube
from .params import P

T_FLANGE = 8.0      # bell flange thickness
T_MOTOR = 6.0       # bell motor-plate thickness
WALL = 3.0          # bell cone wall


class DriveModule:
    def __init__(self, joint: str, origin, zdir, xdir):
        self.j = joint
        self.red = P.reducer(joint)
        self.mot = P.motor(joint)
        self.loc = frame(origin, zdir, xdir)
        self.origin, self.zdir = origin, zdir
        r = self.red
        self.z_fix = r["out_proj"] + r["len"]
        self.z_plate1 = self.z_fix + P.pt
        self.z_motor = self.z_fix + r["input_gap"]
        self.Lb = self.z_motor - self.z_plate1
        if self.Lb < T_FLANGE + T_MOTOR + 2:
            raise ValueError(f"{joint}: input_gap too small for bell ({self.Lb:.1f} mm)")
        fb = r["fix_bolt"]
        self.bell_flange_d = max(r["od"], r["fix_pcd"] + P.sleeve_d(fb) + 2 * P.fit["min_wall"])
        m = self.mot
        self.motor_bolt_r = m["bolt_spacing"] / math.sqrt(2)
        self.cone_top_d = 2 * (self.motor_bolt_r - P.head_d(m["bolt"]) / 2 - 0.8)
        self.cone_bot_d = r["fix_pcd"] - P.head_d(fb) - 3.0
        self.inner_d = self.cone_top_d - 2 * WALL
        self.spigot_h = P.pt - r["pilot_h"] - 0.5
        self.motor_end = self.z_motor + m["length"]

    # ------------------------------------------------------------ world --
    def W(self, wp):
        return placed(wp, self.loc)

    def point(self, z: float):
        """World coordinates of the axis point at local z."""
        o, d = self.origin, self.zdir
        return tuple(o[i] + d[i] * z for i in range(3))

    # ------------------------------------------------- purchased envelopes --
    def reducer_local(self) -> cq.Workplane:
        r = self.red
        body = cyl(r["out_d"], r["out_proj"])
        body = body.union(tube(r["od"], 16.0, r["len"], (0, 0, r["out_proj"])))
        body = body.union(cyl(r["pilot_d"], r["pilot_h"], (0, 0, self.z_fix)))
        body = body.cut(cyl(16.0, self.z_fix + r["pilot_h"] + 1, (0, 0, -0.5)))
        return body

    def motor_local(self) -> cq.Workplane:
        m = self.mot
        s = m["side"]
        body = box(-s / 2, s / 2, -s / 2, s / 2, self.z_motor, self.motor_end)
        body = body.edges("|Z").chamfer(min(4.0, s * 0.08))
        body = body.union(cyl(m["pilot_d"], m["pilot_h"], (0, 0, self.z_motor - m["pilot_h"])))
        body = body.union(cyl(m["shaft_d"], m["shaft_l"], (0, 0, self.z_motor - m["shaft_l"])))
        return body

    # --------------------------------------------------------- printed bell --
    def bell_local(self) -> cq.Workplane:
        r, m = self.red, self.mot
        z0, z1 = self.z_plate1, self.z_motor
        s = m["side"]
        flange = cyl(self.bell_flange_d, T_FLANGE, (0, 0, z0))
        cone_h = (z1 - T_MOTOR) - (z0 + T_FLANGE)
        cone = (cq.Workplane("XY").workplane(offset=z0 + T_FLANGE)
                .circle(self.cone_bot_d / 2).workplane(offset=cone_h)
                .circle(self.cone_top_d / 2).loft(combine=True))
        mplate = box(-s / 2, s / 2, -s / 2, s / 2, z1 - T_MOTOR, z1)
        mplate = mplate.edges("|Z").fillet(3.0)
        spigot = tube(r["pilot_d"] - P.fit["fit_slip"], self.inner_d, self.spigot_h, (0, 0, z0 - self.spigot_h))
        b = flange.union(cone).union(mplate).union(spigot)
        # bore + motor pilot
        b = b.cut(cyl(self.inner_d, z1 - z0 + self.spigot_h + 0.2, (0, 0, z0 - self.spigot_h - 0.1)))
        b = b.cut(cyl(m["pilot_d"] + 0.3, T_MOTOR + 0.2, (0, 0, z1 - T_MOTOR - 0.1)))
        # coupling access windows (set screws)
        wh = cone_h - 2.0
        if wh > 3.0:
            b = b.cut(box(-self.bell_flange_d, self.bell_flange_d, -6, 6, z0 + T_FLANGE + 1.0, z0 + T_FLANGE + 1.0 + wh))
        # fixed-ring bolt sleeves
        b = holes_z(b, circle_pts(r["fix_pcd"] / 2, r["fix_n"], 180.0 / r["fix_n"]),
                    P.sleeve_d(r["fix_bolt"]), z0 - 0.1, z0 + T_FLANGE + 0.1)
        # motor screws (heads on the cone side; assemble motor first, ball-end key)
        hb = m["bolt_spacing"] / 2
        b = holes_z(b, [(hb, hb), (-hb, hb), (-hb, -hb), (hb, -hb)], P.clear_d(m["bolt"]),
                    z1 - T_MOTOR - 0.1, z1 + 0.1)
        return b

    # -------------------------------------------------------------- cutters --
    def plate_cutter_local(self) -> cq.Workplane:
        r = self.red
        c = cyl(r["pilot_d"] + 0.05, P.pt + 1.0, (0, 0, self.z_fix - 0.5))
        return c.union(_pattern(r["fix_pcd"] / 2, r["fix_n"], 180.0 / r["fix_n"], P.clear_d(r["fix_bolt"]),
                                self.z_fix - 0.5, self.z_fix + P.pt + 0.5))

    def hub_cutter_local(self, depth: float, keep: float = 8.0) -> cq.Workplane:
        """Output-side mount into a hub occupying z in [-depth, 0]."""
        r = self.red
        b = r["out_bolt"]
        pts = circle_pts(r["out_pcd"] / 2, r["out_n"], 0.0)
        c = _pattern(r["out_pcd"] / 2, r["out_n"], 0.0, P.clear_d(b), -depth - 1, 0.5)
        c = c.union(_pattern(r["out_pcd"] / 2, r["out_n"], 0.0, P.head_d(b) + 0.6, -depth - 1, -keep))
        # two dowel holes between bolts
        c = c.union(_pattern(r["out_pcd"] / 2, 2, 180.0 / r["out_n"], P.fit["dowel"], -keep, 0.5))
        return c

    # --------------------------------------------------------- fasteners --
    def fasteners(self) -> list[Fastener]:
        r, m = self.red, self.mot
        lf = T_FLANGE + P.pt + 6
        return [
            Fastener(f"ISO 4762 {r['fix_bolt']}x{_std_len(lf)} 12.9", r["fix_n"], f"{self.j} bell/plate -> unit fixed ring"),
            Fastener(f"Steel compression sleeve {r['fix_bolt']} x {T_FLANGE:.0f} mm", r["fix_n"], f"{self.j} bell"),
            Fastener(f"ISO 4762 {m['bolt']}x{_std_len(T_MOTOR + 5)} 12.9" + (" + ISO 4032 nut" if m["frame"] == "nema23" else ""),
                     4, f"{self.j} motor -> bell"),
            Fastener(f"ISO 4762 {r['out_bolt']} (length per hub) 12.9", r["out_n"], f"{self.j} output disc -> hub"),
            Fastener(f"ISO 8734 dowel {P.fit['dowel']:.0f}x12 m6", 2, f"{self.j} output disc -> hub"),
        ]


def _pattern(radius, n, phase, d, z0, z1) -> cq.Workplane:
    w = None
    for x, y in circle_pts(radius, n, phase):
        c = cyl(d, z1 - z0, (x, y, z0))
        w = c if w is None else w.union(c)
    return w


def _std_len(l: float) -> int:
    for s in (6, 8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80):
        if s >= l:
            return s
    return int(math.ceil(l / 10) * 10)
