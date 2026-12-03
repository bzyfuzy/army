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
    overhang_mm2: float | None = None   # printed: unsupported area in print orientation
    layer: str = "mech"       # mech = mechanical structure / purchased; skin = exterior design surface
    sweep: bool = True        # include in joint-rotation collision sweeps
    support_note: str = ""    # skin part that NEEDS supports: why it is unavoidable + how the surface is finished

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


# --------------------------------------------------------------------------- #
#  Frames, half-spaces, splitting, print orientation
# --------------------------------------------------------------------------- #
def frame_xy(origin, xdir, ydir) -> cq.Location:
    """Location whose local X/Y axes map to world xdir/ydir (local Z = X x Y)."""
    x, y = V(*xdir), V(*ydir)
    return cq.Location(cq.Plane(origin=V(*origin), xDir=x, normal=x.cross(y)))


def halfspace(point, normal, size: float = 4000.0) -> cq.Shape:
    """Solid box filling the side of the plane (point, normal) that normal points into."""
    n = V(*normal).normalized()
    ref = V(1, 0, 0) if abs(n.x) < 0.9 else V(0, 1, 0)
    xd = ref.cross(n).normalized()
    b = cq.Solid.makeBox(size, size, size, V(-size / 2, -size / 2, 0))
    return b.moved(cq.Location(cq.Plane(origin=V(*point), xDir=xd, normal=n)))


def split(shape, planes, min_vol: float = 5.0) -> list:
    """Cut a solid by a list of planes (point, normal). Returns non-empty solids."""
    pieces = [solid(shape)]
    for pt_, n in planes:
        nxt = []
        for p in pieces:
            for sgn in (1, -1):
                h = halfspace(pt_, tuple(sgn * c for c in n))
                q = p.intersect(h)
                for s in (q.Solids() if hasattr(q, "Solids") else [q]):
                    if s.Volume() > min_vol:
                        nxt.append(s)
        pieces = nxt
    return pieces


ORIENTS = [[], [("x", 180)], [("x", 90)], [("x", -90)], [("y", 90)], [("y", -90)]]


def _rot_np(rots):
    import numpy as np
    R = np.eye(3)
    for axis, ang in rots:
        a = math.radians(ang)
        c, s = math.cos(a), math.sin(a)
        M = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
             "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
             "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
        R = np.array(M) @ R
    return R


def mesh(shape, tol: float = 0.3):
    import numpy as np
    verts, tris = solid(shape).tessellate(tol, 0.35)
    v = np.array([(p.x, p.y, p.z) for p in verts])
    t = np.array(tris, dtype=int)
    return v, t


def overhang(v, t, rots, crit_deg: float = 44.0, bed_tol: float = 1.0):
    """Unsupported downward area [mm^2] and bbox when the mesh is printed with
    rotations `rots` (bed = min Z). 45 deg faces are printable (crit 44 deg leaves
    1 deg for tessellation noise). A facet is an overhang when its outward
    normal is closer than crit_deg to straight down and it lies above the first
    bed_tol mm (first-layer engraving and edge-fillet starts are bridged/ignored)."""
    import numpy as np
    w = v @ _rot_np(rots).T
    a, b, c = w[t[:, 0]], w[t[:, 1]], w[t[:, 2]]
    n = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(n, axis=1)
    nz = n[:, 2] / np.maximum(2 * area, 1e-12)
    z0 = w[:, 2].min()
    on_bed = np.maximum(np.maximum(a[:, 2], b[:, 2]), c[:, 2]) <= z0 + bed_tol
    bad = (nz < -math.cos(math.radians(crit_deg))) & ~on_bed
    ext = w.max(axis=0) - w.min(axis=0)
    return float(area[bad].sum()), tuple(float(e) for e in ext)


def auto_orient(shape, max_part: float, candidates=None):
    """Pick the axis-aligned print orientation with the least overhang that fits
    max_part. Returns (rots, overhang_mm2). Falls back to the smallest bbox."""
    v, t = mesh(shape)
    best = None
    for rots in candidates or ORIENTS:
        oh, ext = overhang(v, t, rots)
        fits = max(ext) <= max_part - 0.2
        key = (not fits, round(oh, -1), ext[2])
        if best is None or key < best[0]:
            best = (key, rots, oh)
    return best[1], best[2]
