"""Exterior skin: the industrial-design layer of BZY-ARM.

Separated from the mechanical structure on purpose (docs/06_industrial_design.md):
  * covers carry no joint load; structure and drives are in assembly.py / drive.py
  * every cover is generated from the layout (B.lay) + [skin] in config/cad.toml,
    so it follows any change of reach, drive or reducer
  * every cover is split automatically into pieces <= seg_max that print on a
    Voron 0.2; print orientation is chosen in build.py by least overhang

Concepts (docs/06): A = sculpted capsule (selected), B = faceted, C = exoskeleton
(joint pods only, structure exposed). All three are real geometry from this file.

Concealed fixing scheme for joint pods: three M3 tie rods run from heat-set
inserts in the motor bell flange to a printed spider behind the motor; the end
cap twist-locks (bayonet) onto the spider and clamps the ring segments against
the bell flange. No fastener is visible; one cap off gives motor/encoder access.

Coordinates: CAD home pose, BEFORE the D_BASE (a1) shift, J2 axis at x = 0.
"""
from __future__ import annotations

import math

import cadquery as cq

from .geom import Fastener, Part, V, box, cyl, frame, frame_xy, placed, solid, split, tube
from .params import P

SK = P.cad["skin"]
C_RED = (0.50, 0.05, 0.06)        # primary: deep industrial red (links)
C_BLACK = (0.07, 0.07, 0.08)      # secondary: matte black (joints, base)
C_GRAPHITE = (0.24, 0.25, 0.27)   # accent: dark graphite (caps, skirt, plugs)
C_PACF = (0.18, 0.18, 0.20)


# --------------------------------------------------------------------------- #
def build_skin(B, concept: str = "A"):
    concept = concept.upper()
    L = B.lay
    B.lay["concept"] = concept
    _base(B, L, concept)
    if concept != "C":
        _shoulder(B, L, concept)
        _upper_arm(B, L, concept)
        _forearm_rear(B, L, concept)
        _forearm_cover(B, L)
    # joint pods (all concepts)
    J2, J3, J5 = L["J2"], L["J3"], L["J5"]
    z0_2 = J2.z_tie0 + SK["gap"] + SK["panel_gap"] if concept != "C" else J2.z_plate1 + 0.6
    _pod(B, J2, z0_2, SK["r_j2pod"], "link1", "P-J2-POD", concept)
    z0_3 = (L["ua_y1"] + SK["panel_gap"] - L["y_out3"]) if concept != "C" else J3.z_plate1 + 0.6
    _pod(B, J3, z0_3, SK["r_big"], "link2", "P-J3-POD", concept)
    _pod(B, J5, J5.z_plate1 + SK["panel_gap"], SK["r_small"], "link4", "P-J5-POD", concept)
    _chambers(B, L, concept)


# --------------------------------------------------------------------------- helpers
def _soft(wp, sel_edges, r, concept):
    """Concept A: fillet. Concept B: chamfer (faceted language)."""
    try:
        e = wp.edges(sel_edges) if isinstance(sel_edges, str) else sel_edges(wp)
        return e.chamfer(r * 0.6) if concept == "B" else e.fillet(r)
    except Exception:  # noqa: BLE001  (OCC fillet failure: keep sharp, flagged in notes)
        return wp


def _soft_print(wp, sel_edges, r, concept):
    """Printable soft edge: 45 deg chamfer + small fillet on the face side, so a
    face printed on the bed has no overhanging edge. Concept B: chamfer only."""
    sel = (lambda w_: w_.edges(sel_edges)) if isinstance(sel_edges, str) else sel_edges
    def ok(a_, b_):   # OCC can return an invalid solid without raising: validate every stage
        v = b_.val()
        return v.isValid() and v.Volume() <= a_.val().Volume() + 1e-6

    try:
        c = sel(wp).chamfer(0.75 * r)
    except Exception:  # noqa: BLE001
        return wp
    if not ok(wp, c):
        return wp
    if concept == "B":
        return c
    try:
        f = c.faces(">Z or <Z").edges().fillet(0.3 * r)
    except Exception:  # noqa: BLE001
        return c
    return f if f.val().isValid() else c


def _emit(B, shape, pid, desc, link, color, *, material="asa", profile="shell", planes=(), notes="", layer="skin",
          kind="printed", subplanes=None):
    """Split `shape` by planes (+ optional per-piece sub-planes) and add the pieces."""
    v = shape.val() if hasattr(shape, "val") else shape
    if not v.isValid() or v.Volume() < 1.0:
        raise RuntimeError(f"{pid}: skin shell is invalid/empty before splitting (failed boolean or edge op)")
    pieces = split(shape, list(planes))
    if not pieces:
        raise RuntimeError(f"{pid}: split produced no pieces")
    if subplanes:
        out = []
        for pc in pieces:
            bb = pc.BoundingBox()
            out += split(pc, subplanes(bb))
        pieces = out
    pieces.sort(key=lambda s_: (round(s_.Center().z), round(s_.Center().x), round(s_.Center().y)))
    n = len(pieces)
    for k, pc in enumerate(pieces):
        B.add(Part(f"{pid}-{k + 1:02d}" if n > 1 else pid, f"{desc}" + (f" piece {k + 1}/{n}" if n > 1 else ""), kind, link,
                   cq.Workplane(obj=pc), material, profile, print_rot="auto", maturity="L2", color=color, notes=notes,
                   layer=layer))
    return [f"{pid}-{k + 1:02d}" if n > 1 else pid for k in range(n)]


def _revolve(pts) -> cq.Workplane:
    """Solid of revolution about local Z from an (r, z) polyline."""
    return cq.Workplane("XZ").polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0))


def _cap(Rc: float, z_face: float, depth: float, concept: str) -> cq.Workplane:
    """End cap, outer face at z_face (normal +Z), skirt toward -Z.
    Edge = 'printable fillet': 45 deg tangent start + arc, so the cap prints
    face-down with no overhang. Concept B: plain 45 deg chamfer."""
    w, rf = SK["wall"], SK["cap_fillet"]
    wp = cq.Workplane("XZ").moveTo(0, z_face)
    if concept == "B":
        c = rf * 0.6
        wp = wp.lineTo(Rc - c, z_face).lineTo(Rc, z_face - c)
    else:
        wp = (wp.lineTo(Rc - 0.586 * rf, z_face).lineTo(Rc - 0.293 * rf, z_face - 0.293 * rf)
              .threePointArc((Rc - rf + rf * math.sin(math.radians(67.5)), z_face - rf + rf * math.cos(math.radians(67.5))),
                             (Rc, z_face - rf)))
    wp = wp.lineTo(Rc, z_face - depth).lineTo(Rc - w, z_face - depth).lineTo(Rc - w, z_face - w).lineTo(0, z_face - w).close()
    cap = wp.revolve(360, (0, 0, 0), (0, 1, 0))
    try:
        logo = cq.Workplane("XY").workplane(offset=z_face).text("BZY", Rc * 0.42, -0.6, combine=False,
                                                                 halign="center", valign="center")
        cap = cap.cut(logo)
    except Exception:  # noqa: BLE001
        pass
    return cap


# --------------------------------------------------------------------------- joint pods
def _pod(B, M, z0: float, R: float, link: str, pid: str, concept: str):
    """Cover over a coaxial drive module from local z0 to behind the motor."""
    w, pg = SK["wall"], SK["panel_gap"]
    Rc = min(R, SK["cap_max_r"])
    z_sp0 = M.motor_end + 1.0
    z_sp1 = z_sp0 + 4.0
    z_face = z_sp1 + 0.8 + w
    z_r1 = z_face - SK["cap_len"] - pg
    taper = 12.0 if Rc < R - 0.01 else 0.0
    if taper:
        prof = [(R - w, z0), (R, z0), (R, z_r1 - taper), (Rc, z_r1), (Rc - w, z_r1), (R - w, z_r1 - taper)]
    else:
        prof = [(R - w, z0), (R, z0), (R, z_r1), (R - w, z_r1)]
    ring = _revolve(prof)
    if concept == "B":   # faceted: octagonal prism, flats at radius R
        oc = cq.Workplane("XY").workplane(offset=z0).polygon(8, 2 * R / math.cos(math.pi / 8)).extrude(z_r1 - z0)
        ring = oc.cut(cyl(2 * (R - w), z_r1 - z0 + 2, (0, 0, z0 - 1)))
    n = max(1, math.ceil((z_r1 - z0) / SK["seg_max"]))
    planes = [((0, 0, z0 + k * (z_r1 - z0) / n), (0, 0, 1)) for k in range(1, n)]
    if 2 * R > P.cad["print"]["max_part"] - 1:
        planes.append(((0, 0, 0), (0, 1, 0)))     # split rings into halves
    pieces = split(ring, planes)
    ring_ids = []
    for k, pc in enumerate(sorted(pieces, key=lambda s_: (s_.Center().z, s_.Center().y))):
        pid_k = f"{pid}-R{k + 1}"
        ring_ids.append(pid_k)
        B.add(Part(pid_k, f"{M.j} pod ring {k + 1}/{len(pieces)}", "printed", link, placed(pc, M.loc), "asa", "shell",
                   print_rot="auto", maturity="L2", color=C_BLACK, layer="skin",
                   notes="clamped between bell flange and cap by the tie rods; no visible fasteners"))
    cap = _cap(Rc, z_face, SK["cap_len"], concept)
    B.add(Part(f"{pid}-CAP", f"{M.j} pod end cap (bayonet, engraved)", "printed", link, M.W(cap), "asa", "shell",
               print_rot="auto", maturity="L2", color=C_GRAPHITE, layer="skin",
               notes="twist-lock onto spider; 1 hidden M3 lock screw on the underside"))
    # spider + tie rods (concealed fixing)
    sp = tube(2 * (M.r_tie + 3.5), 24.0, z_sp1 - z_sp0, (0, 0, z_sp0))
    rods = None
    for x, y in M.tie_pts():
        sp = sp.cut(cyl(P.clear_d("M3"), z_sp1 - z_sp0 + 1, (x, y, z_sp0 - 0.5)))
        r_ = cyl(3.0, z_sp1 - 0.2 - M.z_tie0, (x, y, M.z_tie0))
        rods = r_ if rods is None else rods.union(r_)
    B.add(Part(f"{pid}-SPIDER", f"{M.j} cover spider (tie-rod plate, bayonet seat)", "printed", link, M.W(sp), "pa_cf",
               "structural", print_rot="auto", maturity="L2", color=C_PACF, layer="skin"))
    B.add(Part(f"PUR-{M.j}-TIEROD", f"{M.j} M3 A2 threaded tie rods L={z_sp1 - 0.2 - M.z_tie0:.0f} (x3, shown together)",
               "purchased", link, M.W(rods), "steel", qty=3, maturity="L1", color=(0.6, 0.6, 0.62), layer="skin"))
    B.fasteners += [Fastener("M3 heat-set insert (tie-rod anchor)", 3, f"{M.j} bell flange"),
                    Fastener("ISO 4032 M3 nut, A2 (in spider nut traps)", 3, f"{M.j} spider"),
                    Fastener("ISO 4026 M3x4 set screw (cap lock, underside)", 1, f"{M.j} cap")]
    d = M.zdir
    B.service.append((f"{M.j} motor / encoder (pod)", [f"{pid}-CAP"] + ring_ids[::-1], tuple(d), z_face - z0 + 8, None))


# --------------------------------------------------------------------------- base
def _base(B, L, concept):
    w = SK["wall"]
    z0, z1 = L["bp"], L["T0"] - SK["panel_gap"]
    zm = min(z1 - 10, L["J1"].point(L["J1"].z_fix)[2] + 2.0)          # just above the J1 plate
    side = P.s["base_box"]
    rt = SK["base_top_d"] / 2

    def loft(off, za, zb):
        if concept == "B":
            sq = cq.Sketch().rect(side - 2 * off, side - 2 * off).vertices().chamfer(SK["base_corner_r"])
            top = cq.Sketch().regularPolygon(rt - off, 8)
        else:
            sq = cq.Sketch().rect(side - 2 * off, side - 2 * off).vertices().fillet(SK["base_corner_r"] - off)
            top = cq.Sketch().circle(rt - off)
        lw = cq.Workplane("XY").workplane(offset=za).placeSketch(sq, top.moved(cq.Location(V(0, 0, zm - za)))).loft()
        return lw.union(cq.Workplane("XY").workplane(offset=zm).placeSketch(top).extrude(zb - zm))

    outer = loft(0, z0, z1)
    inner = loft(w, z0 - 1, z1 + 1)
    shell = outer.cut(inner)
    planes = [((0, 0, 0), (1, 0, 0)), ((0, 0, 0), (0, 1, 0)), ((0, 0, zm - 6), (0, 0, 1))]
    _emit(B, shell, "P-BASE", "Base enclosure", "base", C_BLACK, planes=planes,
          notes="tongue/groove seams; M4 from below through the base plate into heat-set inserts (concealed)")
    B.fasteners.append(Fastener("ISO 4762 M4x10 + M4 heat-set insert", 8, "base enclosure (from below)"))


# --------------------------------------------------------------------------- shoulder (link1)
def _shoulder(B, L, concept):
    w, pg, gap = SK["wall"], SK["panel_gap"], SK["gap"]
    H, T0, a1 = L["H"], L["T0"], L["a1"]
    Rs = SK["r_shoulder"]
    r_sk = SK["base_top_d"] / 2
    z_b = T0 + pg
    z_sk = T0 + L["tt"] + gap + w
    y_h0 = L["ua_y1"] + pg
    J2 = L["J2"]
    y_h1 = L["hub_w"] / 2 + J2.z_tie0 + gap                 # head covers tower + J2 bell flange
    head_o = _soft(box(-Rs, Rs, y_h0, y_h1, z_sk, H), "|Z", SK["edge_r"], concept)
    head_o = head_o.union(cyl(2 * Rs, y_h1 - y_h0, (0, y_h0, H), (0, 1, 0)))
    head_i = box(-(Rs - w), Rs - w, y_h0 + w, y_h1 - w, z_sk - 1, H)
    head_i = head_i.union(cyl(2 * (Rs - w), y_h1 - y_h0 - 2 * w, (0, y_h0 + w, H), (0, 1, 0)))
    head = head_o.cut(head_i)
    r_u2 = P.reducer("J2")["od"] / 2 + 0.5
    head = head.cut(cyl(2 * r_u2, w + 2, (0, y_h0 - 1, H), (0, 1, 0)))               # J2 unit passes the face
    head = head.cut(cyl(2 * (Rs - w), w + 2, (0, y_h1 - w - 1, H), (0, 1, 0)))       # open into the J2 pod
    # plinth: disc over the turntable + the head footprint, head sits on its top face
    pl_o = cyl(2 * r_sk, z_sk - z_b, (-a1, 0, z_b)).union(
        _soft(box(-Rs, Rs, 0, y_h1, z_b, z_sk), "|Z", SK["edge_r"], concept))
    pl_i = cyl(2 * (r_sk - w), z_sk - w - (z_b - 1), (-a1, 0, z_b - 1)).union(
        box(-(Rs - w), Rs - w, 0, y_h1 - w, z_b - 1, z_sk - w))
    skirt = pl_o.cut(pl_i).cut(box(-(Rs - w), Rs - w, y_h0 + w, y_h1 - w, z_sk - w - 1, z_sk + 1))
    _emit(B, skirt, "P-SKIRT", "Shoulder skirt (turntable cover)", "link1", C_GRAPHITE,
          planes=[((-a1, 0, 0), (1, 0, 0)), ((0, 0, 0), (0, 1, 0)), ((0, 2 * y_h1 / 3, 0), (0, 1, 0))],
          notes="M3 into heat-set inserts in the turntable edge, from inside before the head is fitted")
    _emit(B, head, "P-SHOULDER", "Shoulder head cover", "link1", C_RED,
          planes=[((0, 0, 0), (1, 0, 0)), ((0, 0, H), (0, 0, 1))],
          notes="halves keyed by Ø3 dowels; fixed to the tower with M3 inside the J2 pod (concealed)")
    B.fasteners += [Fastener("ISO 7380 M3x8 + M3 heat-set insert", 12, "shoulder skirt + head (internal)"),
                    Fastener("ISO 8734 dowel 3x10 m6", 8, "cover seams")]


# --------------------------------------------------------------------------- upper arm (link2)
def _bone_outline(R: float, Wm: float, Lg: float, u1: float, u4: float, du: float = 8.0):
    """Side-view outline of the sculpted upper arm as exact edges: true semicircles
    about J2 (u=0) and J3 (u=Lg) joined by two side splines (tangent to the arcs)
    with a smooth waist of half-width Wm between u1 and u4. Exact arcs keep the
    outline offsettable, so chamfers/fillets on it are robust."""
    def ss(t):
        t = min(max(t, 0.0), 1.0)
        return t * t * (3 - 2 * t)
    span = u4 - u1

    def d(u):
        bump = ss((u - u1) / (0.35 * span)) * ss((u4 - u) / (0.35 * span))
        return R - (R - Wm) * bump
    nu = max(2, int(Lg / du))
    us = [Lg * k / nu for k in range(nu + 1)]
    right = [V(d(u), u, 0) for u in us]
    left = [V(-d(u), u, 0) for u in reversed(us)]
    up, dn = V(0, 1, 0), V(0, -1, 0)
    return [
        cq.Edge.makeSpline(right, tangents=[up, up]),
        cq.Edge.makeThreePointArc(V(R, Lg, 0), V(0, Lg + R, 0), V(-R, Lg, 0)),
        cq.Edge.makeSpline(left, tangents=[dn, dn]),
        cq.Edge.makeThreePointArc(V(-R, 0, 0), V(0, -R, 0), V(R, 0, 0)),
    ]


def _extrude_outline(edges, z0, z1) -> cq.Workplane:
    f = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    s = cq.Solid.extrudeLinear(f, V(0, 0, z1 - z0)).translate(V(0, 0, z0))
    return cq.Workplane(obj=s)


def _upper_arm(B, L, concept):
    w, pg = SK["wall"], SK["panel_gap"]
    H, Lg = L["H"], L["z3"] - L["H"]
    R = SK["r_big"]
    Wm = SK["waist"] * R
    u1 = L["sock_top"] - H + 6
    u4 = L["el_bot"] - H - 6
    y0, y1 = L["ua_y0"], L["ua_y1"]
    loc = frame_xy((0, 0, H), (1, 0, 0), (0, 0, 1))            # local x = world x, y = world z, z = -world y
    outer = _extrude_outline(_bone_outline(R, Wm, Lg, u1, u4), -y1, -y0)
    outer = _soft_print(outer, lambda wp: wp.faces(">Z or <Z").edges(), SK["edge_r"], concept)
    inner = _extrude_outline(_bone_outline(R - w, Wm - w, Lg, u1, u4), -y1 + w, -y0 - w)
    inner = _soft_print(inner, lambda wp: wp.faces(">Z or <Z").edges(), max(SK["edge_r"] - w, 1.0), concept)
    bone = placed(outer.cut(inner), loc)
    z3 = L["z3"]
    bone = bone.cut(cyl(2 * 37.0, w + 2, (0, y1 - w - 1, H), (0, 1, 0)))      # J2 hub
    plug_r = 32.0
    bone = bone.cut(cyl(2 * plug_r, w + 2, (0, y0 - 1, H), (0, 1, 0)))                              # J2 service port
    bone = bone.cut(cyl(2 * (P.reducer("J3")["od"] / 2 + 0.5), w + 2, (0, y0 - 1, z3), (0, 1, 0)))  # J3 fixed ring
    d_in = 0.75 * SK["edge_r"] + 1.0     # through the inner chamfer fill too: no ring-shaped ceiling left in print
    bone = bone.cut(cyl(2 * (R - w), w + d_in + 1, (0, y1 - w - d_in, z3), (0, 1, 0)))              # open to J3 pod
    ym = (y0 + y1) / 2
    cuts = [R - 2, Lg - R + 2]
    if cuts[1] - cuts[0] > SK["seg_max"]:
        cuts.insert(1, Lg / 2)
    planes = [((0, ym, 0), (0, 1, 0))] + [((0, 0, H + u), (0, 0, 1)) for u in cuts]
    _emit(B, bone, "P-UPPER-ARM", "Upper-arm cover (sculpted)", "link2", C_RED, planes=planes,
          notes="left/right shells; Ø3 dowels + M3 into inserts inside the drums (behind the service port / J3 pod)")
    plug = cyl(2 * (plug_r - 0.3), w, (0, y0, H), (0, 1, 0)).union(
        tube(2 * (plug_r - 0.3), 2 * (plug_r - 2.5), SK["gap"] - 0.3, (0, y0 + w, H), (0, 1, 0)))   # lip clears the hub collar
    B.add(Part("P-J2-PLUG", "J2 service plug (access to J2 output bolts)", "printed", "link2", plug, "asa", "shell",
               print_rot="auto", maturity="L2", color=C_GRAPHITE, layer="skin", notes="2x Ø6x2 magnets in the hub face"))
    B.service.append(("J2 output bolts (hub)", ["P-J2-PLUG"], (0, -1, 0), 12.0, None))
    B.fasteners += [Fastener("ISO 7380 M3x8 + M3 heat-set insert", 8, "upper-arm shells (internal)"),
                    Fastener("ISO 8734 dowel 3x10 m6", 8, "upper-arm shell seams"),
                    Fastener("Magnet Ø6x2 N42", 2, "J2 service plug")]


# --------------------------------------------------------------------------- forearm rear housing (link3)
def _forearm_rear(B, L, concept):
    w, pg, gap = SK["wall"], SK["panel_gap"], SK["gap"]
    R = SK["r_big"]
    z3, z4, y_f = L["z3"], L["z4"], L["y_f"]
    y_d1 = L["ua_y0"] - pg
    rn = SK["r_nose"]
    y_d0 = min(L["box_y0"] - gap - w, y_f - rn)
    hz = max((L["zt1"] - z4) + gap + w, rn)
    x_c0 = L["x_b0"] - gap - w - 8.0
    x_cf = L["x_pf"] + 6 + gap + w
    x_n1 = L["x_out4"] - pg
    rsec = min(18.0, hz - 2)

    def capsule(off):
        c = box(x_c0 + off, x_cf - off, y_d0 + off, y_d1 - off, z4 - hz + off, z4 + hz - off)
        # round only the top |X edges: the bottom edges run flush into the J3 drum (no step / ridge)
        c = _soft(c, lambda wp: wp.edges("|X").edges(">Z"), max(rsec - off, 1.0), concept)
        try:   # rear flare 34 deg off the print axis (4 radial x 6 axial): no overhang on the bed edge
            return c.faces("<X").edges().chamfer(max(4.0 - 0.4 * off, 0.8), max(6.0 - 0.6 * off, 1.2))
        except Exception:  # noqa: BLE001
            return c

    outer = cyl(2 * R, y_d1 - y_d0, (0, y_d0, z3), (0, 1, 0)).union(capsule(0))
    outer = outer.union(cyl(2 * rn, x_n1 - (x_cf - 1), (x_cf - 1, y_f, z4), (1, 0, 0)))
    inner = cyl(2 * (R - w), y_d1 - y_d0 - 2 * w, (0, y_d0 + w, z3), (0, 1, 0)).union(capsule(w))
    inner = inner.union(cyl(2 * (rn - w), x_n1 - x_cf + w + 2, (x_cf - w - 1, y_f, z4), (1, 0, 0)))
    hs = outer.cut(inner)
    r_h3 = P.reducer("J3")["od"] / 2 + 0.5
    lip = R - w - r_h3                                        # 45 deg cone under the face lip: prints without support
    cone = cq.Workplane("XZ").polyline([(R - w - 0.01, 0), (r_h3, 0), (R - w - 0.01, lip)]).close().revolve(
        360, (0, 0, 0), (0, 1, 0))
    hs = hs.union(placed(cone, frame((0, y_d1 - w, z3), (0, -1, 0), (1, 0, 0))))
    hs = hs.cut(cyl(2 * r_h3, w + lip + 2, (0, y_d1 - w - lip - 1, z3), (0, 1, 0)))
    for p_ in B.parts:                                        # skin conforms to the structure it covers
        if p_.pid in ("M-FA-BOX", "M-J4-NOSE"):
            hs = hs.cut(p_.shape)
    x_cap = L["x_b0"] - 0.5
    cap = hs.intersect(box(x_c0 - 1, x_cap - pg / 2, -400, 400, -400, 1000))
    body = hs.intersect(box(x_cap + pg / 2, 1000, -400, 400, -400, 1000))
    _emit(B, cap, "P-FA-REARCAP", "Forearm rear service cover (J4 motor)", "link3", C_GRAPHITE,
          notes="bayonet on the box rear edge; 1 hidden M3 lock screw underneath")
    B.service.append(("J4 motor / encoder (rear cover)", ["P-FA-REARCAP"], (-1, 0, 0), 25.0, None))
    planes = [((x_cf, 0, 0), (1, 0, 0)), ((0, 0, 0), (1, 0, 0))]
    _emit(B, body, "P-FOREARM-HSG", "Forearm rear housing (elbow)", "link3", C_RED, planes=planes,
          subplanes=lambda bb: [((0, 0, z4 - hz), (0, 0, 1))] if bb.xmax < x_cf + 0.5 else [],
          notes="pieces keyed by Ø3 dowels, M3 into the box plates from inside (concealed)")
    B.fasteners += [Fastener("ISO 7380 M3x8 + M3 heat-set insert", 10, "forearm housing (internal)")]


def _forearm_cover(B, L):
    w, pg = SK["wall"], SK["panel_gap"]
    rn = SK["r_nose"]
    x0, x1 = L["x_out4"] + pg, L["x_w0"] - pg
    c = tube(2 * rn, 2 * (rn - w), x1 - x0, (x0, L["y_f"], L["z4"]), (1, 0, 0))
    B.add(Part("P-FOREARM", "Forearm cover (J4 output)", "printed", "link4", c, "asa", "shell", print_rot="auto",
               maturity="L2", color=C_RED, layer="skin", notes="slides on before the wrist; clamped by the wrist column"))


# --------------------------------------------------------------------------- checks
def _chambers(B, L, concept):
    """Harness wrap chambers at each joint crossing: radial room between the
    inner obstacle and the cover inner wall must take the bundle + 0.5 mm."""
    need = SK["bundle_d"] + 0.5
    w = SK["wall"]
    rows = [
        ("J1", SK["base_top_d"] / 2 - w, P.reducer("J1")["od"] / 2, "base enclosure around the J1 unit"),
        ("J5", SK["r_small"] - w, P.reducer("J5")["od"] / 2, "J5 pod around the J5 unit"),
    ]
    if concept != "C":
        rows += [
            ("J2", SK["r_big"] - w, 36.0, "upper-arm drum around the J2 hub"),
            ("J3", SK["r_big"] - w, P.reducer("J3")["od"] / 2, "upper-arm drum around the J3 unit"),
            ("J4", SK["r_nose"] - w, L["nose_r"], "nose cover around the J4 bearing nose"),
        ]
    for j, r_o, r_i, where in rows:
        B.check(f"Harness wrap chamber {j} ({where}) >= bundle + 0.5", r_o - r_i >= need,
                f"{r_o - r_i:.1f} mm radial (bundle Ø{SK['bundle_d']:.0f})")
