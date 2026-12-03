"""Geometry helpers and the Part record."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cadquery as cq

V = cq.Vector


def cyl(d: float, h: float, base=(0, 0, 0), axis=(0, 0, 1)) -> cq.Workplane:
    """Solid cylinder of diameter d, height h, starting at base along axis."""
    return cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, h, V(*base), V(*axis)))


def tube(od: float, idia: float, h: float, base=(0, 0, 0), axis=(0, 0, 1)) -> cq.Workplane:
    return cyl(od, h, base, axis).cut(cyl(idia, h + 0.02, tuple(b - 0.01 * a for b, a in zip(base, axis)), axis))


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane(obj=cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0)))


def circle_pts(r: float, n: int, phase_deg: float = 0.0):
    return [(r * math.cos(math.radians(phase_deg + 360.0 * i / n)),
             r * math.sin(math.radians(phase_deg + 360.0 * i / n))) for i in range(n)]


def holes_z(wp: cq.Workplane, pts, d: float, z0: float, z1: float) -> cq.Workplane:
    """Cut axial (Z) holes of diameter d at XY points from z0 to z1."""
    for x, y in pts:
        wp = wp.cut(cyl(d, z1 - z0, (x, y, z0)))
    return wp


def solid(wp) -> cq.Shape:
    if isinstance(wp, cq.Shape):
        return wp
    vals = [v for v in wp.vals() if isinstance(v, cq.Shape)]
    return vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)


def frame(origin, zdir, xdir) -> cq.Location:
    """Location mapping a local frame (z along zdir) onto the world."""
    return cq.Location(cq.Plane(origin=V(*origin), xDir=V(*xdir), normal=V(*zdir)))


def placed(wp, loc: cq.Location) -> cq.Workplane:
    return cq.Workplane(obj=solid(wp).moved(loc))


@dataclass
class Part:
    """One manufactured or purchased item.

    `shape` is in WORLD coordinates (CAD home pose). `link` names the
    kinematic link it moves with. For printed parts `print_rot` is a list of
    (axis, degrees) rotations taking the world shape into its print
    orientation (layers in XY, bed at min Z).
    """
    pid: str
    name: str
    kind: str                 # printed | metal | purchased
    link: str                 # base, link1..link6
    shape: cq.Workplane
    material: str = ""
    profile: str = ""         # printed: structural | shell
    qty: int = 1              # identical instances INCLUDED in this record's shape? no: count only
    print_rot: list = field(default_factory=list)
    orient_note: str = ""
    supports: str = "none"
    maturity: str = "L1"      # L1 interface envelope, L2 detailed pending vendor data, L3 released
    mass_kg: float | None = None   # purchased: catalog mass (overrides volume)
    process: str = ""         # metal: laser / CNC / lathe / stock
    notes: str = ""
    color: tuple = (0.6, 0.6, 0.6)

    @property
    def solid(self) -> cq.Shape:
        return solid(self.shape)

    def print_shape(self) -> cq.Shape:
        s = self.solid
        for axis, ang in self.print_rot:
            ax = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[axis]
            s = s.rotate(V(0, 0, 0), V(*ax), ang)
        bb = s.BoundingBox()
        return s.translate(V(-bb.xmin, -bb.ymin, -bb.zmin))


@dataclass
class Fastener:
    spec: str       # e.g. "ISO 4762 M4x16 12.9"
    qty: int
    where: str
