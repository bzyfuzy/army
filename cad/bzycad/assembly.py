"""BZY-ARM V1 full assembly in the CAD home pose.

Home pose (world, mm, Z up): J1 = J2 = J3 = J4 = J5 = J6 = 0
  * J1 axis   : world Z through the origin
  * J2 axis   : world Y at height H
  * upper arm : vertical (+Z) from J2 to J3
  * J3 axis   : world Y at z3 = H + L2
  * forearm   : horizontal (+X), laterally offset to y = y_f (elbow offset)
  * J4 axis   : world X at (y_f, z3);  J5 axis: world Y at x = L3;  J6 axis = J4 axis
  * flange face at x = L3 + d6  -> reach J2->flange = L2 + L3 + d6 when extended

Every number below is derived from config/*.toml; checks that tie layout
to sizing assumptions are collected in `checks`.
"""
from __future__ import annotations

import math

import cadquery as cq

from .drive import DriveModule, T_FLANGE, _pattern, _std_len
from .geom import Fastener, Part, box, circle_pts, cyl, frame, placed, tube
from .params import P

# colours
C_PACF = (0.18, 0.18, 0.20)
C_ASA = (0.80, 0.11, 0.09)       # accent red: joint covers (ASA)
C_SHELL = (0.20, 0.21, 0.23)     # dark grey: link covers
C_BASE = (0.62, 0.63, 0.66)      # base housing
C_ANOD = (0.72, 0.12, 0.10)      # red-anodised aluminium joint parts
C_AL = (0.74, 0.75, 0.78)
C_MOTOR = (0.08, 0.08, 0.09)
C_RED = (0.45, 0.47, 0.52)
C_STEEL = (0.55, 0.55, 0.58)


class Build:
    def __init__(self):
        self.parts: list[Part] = []
        self.fasteners: list[Fastener] = []
        self.checks: list[tuple[str, bool, str]] = []
        self.kin: dict = {}

    def add(self, *parts: Part):
        self.parts.extend(parts)

    def check(self, name: str, ok: bool, detail: str):
        self.checks.append((name, bool(ok), detail))


def build() -> Build:
    B = Build()
    s, pt, cl = P.s, P.pt, P.clear
    H, L2, L3, d6 = P.H, P.L2, P.L3, P.d6
    z3 = H + L2
    tube_od = P.upper_tube["od"] * 1000
    tube_t = P.upper_tube["wall"] * 1000
    cw = s["clamp_wall"]
    collar_r = tube_od / 2 + cw
    grip = P.arm["geometry"]["tube_clamp_length"] * 1000
    hub_w = s["hub_width"]
    a1 = P.a1                                        # D_BASE
    rise = P.arm["geometry"]["elbow_rise"] * 1000    # D_ELBOW

    # ================================================================ J1 / base
    r1 = P.reducer("J1")
    m1len = P.motor("J1")["length"]
    bp = s["base_plate_t"]
    T0 = bp + s["motor_floor_gap"] + r1["out_proj"] + r1["len"] + r1["input_gap"] + m1len  # J1 output face z
    J1 = DriveModule("J1", (0, 0, T0), (0, 0, -1), (1, 0, 0))
    tt = s["turntable_t"]
    _module_parts(B, J1, "base", "base")

    base_r = s["base_od"] / 2
    so_r = 50.0  # standoff position (x = y = ±so_r)
    j1p_top = T0 - J1.z_fix
    j1p_bot = j1p_top - pt
    base_plate = box(-95, 95, -95, 95, 0, bp).edges("|Z").fillet(10)
    for x, y in ((85, 85), (-85, 85), (-85, -85), (85, -85)):
        base_plate = base_plate.cut(cyl(P.clear_d("M6"), bp + 1, (x, y, -0.5)))
    for x, y in ((so_r, so_r), (-so_r, so_r), (-so_r, -so_r), (so_r, -so_r)):
        base_plate = base_plate.cut(cyl(P.clear_d("M5"), bp + 1, (x, y, -0.5)))
    base_plate = base_plate.cut(cyl(20, bp + 1, (0, -70, -0.5)))  # cable exit
    B.add(Part("M-BASE-PLATE", "Base plate", "metal", "base", base_plate, "al6061", process="laser/waterjet 8 mm + drill/tap",
               maturity="L2", color=C_AL, notes="4x M6 floor mounting; M4 tapped for base-shell tabs"))
    stand = None
    for x, y in ((so_r, so_r), (-so_r, so_r), (-so_r, -so_r), (so_r, -so_r)):
        c = cyl(s["standoff_d"], j1p_bot - bp, (x, y, bp))
        stand = c if stand is None else stand.union(c)
    B.add(Part("M-STANDOFF", "J1 standoff Ø10, M5 tapped both ends (x4, shown together)", "metal", "base", stand,
               "al6061", qty=4, process=f"Ø10 bar, cut {j1p_bot - bp:.1f} mm, tap M5", maturity="L2", color=C_AL))
    bh = s["base_box"] / 2
    jh = bh - 4.0 - 3.0
    j1p = box(-jh, jh, -jh, jh, j1p_bot, j1p_top).edges("|Z").chamfer(s["base_chamfer"] - 2)
    j1p = j1p.cut(J1.W(J1.plate_cutter_local()))
    for x, y in ((so_r, so_r), (-so_r, so_r), (-so_r, -so_r), (so_r, -so_r)):
        j1p = j1p.cut(cyl(P.clear_d("M5"), pt + 1, (x, y, j1p_bot - 0.5)))
    j1p = j1p.cut(box(-12, 12, -jh - 1, -60, j1p_bot - 1, j1p_top + 1))  # harness pass to J1 service loop
    B.add(Part("M-J1-PLATE", "J1 fixed plate", "metal", "base", j1p, "al6061", process="laser 6 mm", maturity="L2", color=C_AL))
    B.fasteners.append(Fastener("ISO 4762 M5x12 12.9", 8, "standoffs to base plate / J1 plate"))

    # base shell quadrants (identical x4): tongue at 0 deg seam, groove at 90 deg seam
    wall = 4.0
    q = _base_quadrant_sq(bh, wall, s["base_chamfer"], s["base_window"], bp, j1p_top)
    for k in range(4):
        B.add(Part("P-BASE-SHELL", "Base shell quadrant (identical x4)", "printed", "base",
                   q.rotate((0, 0, 0), (0, 0, 1), 90 * k), "asa", "shell",
                   print_rot=[("z", -90 * k)], orient_note="Base edge on bed, seams vertical",
                   maturity="L2", color=C_BASE, notes="square chamfered housing; recessed window per face; tongue/groove seams; 2x M4 tabs"))
    B.fasteners.append(Fastener("ISO 7380 M4x8 button", 8, "base shell tabs -> base plate"))

    # turntable (J1 output)
    yR0 = hub_w / 2 + P.reducer("J2")["out_proj"] + P.reducer("J2")["len"]   # J2 fixed face (+y)
    foot = 30.0
    tt_y0, tt_y1 = -48.0, yR0 + pt + foot
    turn = box(-48, 48 + a1, tt_y0, tt_y1, T0, T0 + tt).edges("|Z").fillet(8)
    hub1 = J1.W(J1.hub_cutter_local(tt + 1, keep=tt - 3))
    turn = turn.cut(hub1)
    for xx in (-32 + a1, 32 + a1):
        turn = turn.cut(cyl(P.clear_d("M5"), tt + 1, (xx, tt_y1 - foot / 2, T0 - 0.5)))
    B.add(Part("M-TURNTABLE", "Turntable (J1 output)", "metal", "link1", turn, "al6061", process="laser 8 mm + counterbore + red anodise",
               maturity="L2", color=C_ANOD))

    # ================================================================ J2 / shoulder
    J2 = DriveModule("J2", (0, hub_w / 2, H), (0, 1, 0), (1, 0, 0))
    _module_parts(B, J2, "link1", "link2")
    yoke_top = H + J2.bell_flange_d / 2 + 2
    zf0 = T0 + tt
    # right yoke (carries J2 unit): aluminium angle 6 mm
    yr = box(-48, 48, yR0, yR0 + pt, zf0, yoke_top).union(box(-48, 48, yR0, yR0 + pt + foot, zf0, zf0 + pt))
    yr = yr.cut(J2.W(J2.plate_cutter_local()))
    yr = _foot_holes(yr, yR0 + pt + foot / 2, zf0, pt)
    B.add(Part("M-YOKE-R", "Shoulder tower (carries J2 unit, single-sided)", "metal", "link1", yr, "al6061",
               process="cut from 6 mm aluminium angle or laser + bend + red anodise", maturity="L2", color=C_ANOD))
    # single-sided (cantilever) shoulder: the J2 unit crossed-roller bearing carries the arm
    B.fasteners.append(Fastener("ISO 4762 M5x12 12.9", 4, "shoulder tower foot -> turntable"))

    # upper-arm root hub (J2 output)
    sock_top = H + 46.0
    tube_bot = sock_top - grip
    hub = cyl(72, hub_w, (0, -hub_w / 2, H), (0, 1, 0))
    hub = hub.union(box(-collar_r, collar_r, -hub_w / 2, hub_w / 2, H, sock_top))
    hub = hub.union(box(-collar_r - 10, -collar_r + 1, -8, 8, tube_bot, sock_top))   # clamp ear
    hub = hub.cut(cyl(tube_od, grip + 1, (0, 0, tube_bot)))
    hub = hub.cut(cyl(24, sock_top - H + 1, (0, 0, H)))                                # cable pass
    hub = hub.cut(box(-collar_r - 11, -tube_od / 2 + 0.5, -0.75, 0.75, tube_bot - 1, sock_top + 1))  # clamp slit
    for zz in (tube_bot + 8, sock_top - 8):
        hub = hub.cut(cyl(P.clear_d("M5"), 20, (-collar_r - 5, -10, zz), (0, 1, 0)))
    hub = hub.cut(cyl(P.fit["dowel"], 2 * collar_r + 2, (-collar_r - 1, 0, tube_bot + grip / 2), (1, 0, 0)))
    hub = hub.cut(J2.W(J2.hub_cutter_local(hub_w)))
    B.add(Part("M-UA-HUB", "Upper-arm root hub (J2 output, cantilever, tube clamp)", "metal", "link2", hub, "al6061",
               process="CNC milled 6061 + red anodise", maturity="L2", color=C_ANOD,
               notes="split clamp 2x M5 + radial Ø4 dowel through tube"))
    hub_sweep = math.hypot(collar_r + 10, sock_top - H)
    B.check("J2 hub clears turntable through full J2 range", H - hub_sweep - cl >= T0 + tt,
            f"hub sweep r = {hub_sweep:.1f}, gap = {H - hub_sweep - (T0 + tt):.1f} mm (need >= {cl})")

    # J2 motor cover (ASA, segmented)
    _motor_cover(B, J2, "P-J2-COVER", "link1")

    # ================================================================ upper arm + elbow
    r3 = P.reducer("J3")
    y_fix3 = s["elbow_plate_y"]
    y_out3 = y_fix3 - r3["len"] - r3["out_proj"]
    J3 = DriveModule("J3", (0, y_out3, z3), (0, 1, 0), (1, 0, 0))
    _module_parts(B, J3, "link2", "link3")
    cover3_r = J3.bell_flange_d / 2 + 0.3 + s["shell_wall"]      # J3 motor cover outer radius
    sock3_top = z3 - max(r3["od"] / 2, cover3_r) - cl
    tube_top = sock3_top - 6.0
    utube = tube(tube_od, tube_od - 2 * tube_t, tube_top - tube_bot, (0, 0, tube_bot))
    B.add(Part("M-UA-TUBE", f"Upper-arm tube Ø{tube_od:.0f}x{tube_t:.0f} 6061-T6, L={tube_top - tube_bot:.1f}", "metal", "link2",
               utube, "al6061", process="cut from stock + 2 radial Ø4 dowel holes", maturity="L2", color=C_AL))
    el_bot = tube_top - grip
    elbow = box(-collar_r, collar_r, -collar_r, collar_r, el_bot, sock3_top)
    elbow = elbow.union(box(-collar_r - 10, -collar_r + 1, -8, 8, el_bot, tube_top))
    plate_half = J3.bell_flange_d / 2 + 2
    elbow = elbow.union(box(-plate_half, plate_half, y_fix3, y_fix3 + pt, el_bot, z3 + plate_half))
    elbow = elbow.cut(cyl(tube_od, grip + 0.01, (0, 0, el_bot - 0.01)))
    elbow = elbow.cut(cyl(24, sock3_top - el_bot + 1, (0, 0, el_bot)))
    elbow = elbow.cut(box(-collar_r - 11, -tube_od / 2 + 0.5, -0.75, 0.75, el_bot - 1, tube_top + 0.01))
    for zz in (el_bot + 8, tube_top - 8):
        elbow = elbow.cut(cyl(P.clear_d("M5"), 20, (-collar_r - 5, -10, zz), (0, 1, 0)))
    elbow = elbow.cut(cyl(P.fit["dowel"], 2 * collar_r + 2, (-collar_r - 1, 0, el_bot + grip / 2), (1, 0, 0)))
    elbow = elbow.cut(J3.W(J3.plate_cutter_local()))
    B.add(Part("M-UA-ELBOW", "Elbow collar + J3 plate", "metal", "link2", elbow, "al6061",
               process="CNC milled 6061 + red anodise", maturity="L2", color=C_ANOD))
    B.fasteners += [Fastener("ISO 4762 M5x25 12.9 + nut", 4, "tube clamps (hub, elbow)"),
                    Fastener("ISO 8734 dowel 4x50 m6", 2, "tube cross-pins")]
    _motor_cover(B, J3, "P-J3-COVER", "link2")

    # upper-arm shells (ASA clamshells, ≤100 mm sections)
    sh0, sh1 = sock_top + 0.5, el_bot - 0.5
    _tube_shells(B, tube_od, sh0, sh1, "link2")

    # ================================================================ forearm box (J3 output) + J4
    r4 = P.reducer("J4")
    m4 = P.motor("J4")
    tmp4 = DriveModule("J4", (0, 0, 0), (0, 0, 1), (1, 0, 0))
    bell4_r = tmp4.bell_flange_d / 2
    y_plate3 = y_out3 - pt                         # J3-side plate outer face
    y_f = min(-(collar_r + cl + bell4_r), y_plate3 - cl - m4["side"] / 2)
    y_f = math.floor(y_f)
    x_fix4 = s["j4_plate_x"]
    x_out4 = x_fix4 + r4["len"] + r4["out_proj"]
    z4 = z3 + rise                                    # D_ELBOW
    J4 = DriveModule("J4", (x_out4, y_f, z4), (-1, 0, 0), (0, 0, 1))
    _module_parts(B, J4, "link3", "link4")
    box_y0 = y_f - bell4_r - cl - pt
    zb = bell4_r + cl
    x_b0 = -45.0
    x_p3 = x_fix4 - pt - T_FLANGE - cl                # J3-side plate must end before the J4 bell flange
    fb = box(x_b0, x_p3, y_plate3, y_out3, min(z3, z4) - zb - pt, max(z3, z4) + zb + pt)     # J3 plate
    fb = fb.union(box(x_b0, x_fix4, box_y0, y_out3, z4 + zb, z4 + zb + pt))                 # top
    fb = fb.union(box(x_b0, x_fix4, box_y0, y_out3, z4 - zb - pt, z4 - zb))                 # bottom
    fb = fb.union(box(x_fix4 - pt, x_fix4, box_y0, y_out3, z4 - zb - pt, z4 + zb + pt))     # J4 plate
    fb = fb.cut(J3.W(J3.hub_cutter_local(pt, keep=pt - 2)))
    fb = fb.cut(J4.W(J4.plate_cutter_local()))
    B.add(Part("M-FA-BOX", "Forearm rear box (J3 output, carries J4)", "metal", "link3", fb, "al6061",
               process="CNC milled from solid, or 4 laser plates bolted+doweled + red anodise", maturity="L2", color=C_ANOD,
               notes="open sides closed by printed covers (TODO)"))

    # forearm link (J4 output) - turned aluminium, hollow
    x_w0 = L3 - P.reducer("J5")["od"] / 2 - cl - 12.0     # wrist web start (A/B column 12 mm thick)
    fl_t = 6.0
    x_l1 = x_w0
    flink = cyl(r4["out_pcd"] + 2 * P.head_d(r4["out_bolt"]), 8, (x_out4, y_f, z4), (1, 0, 0))
    flink = flink.union(tube(28, 20, x_l1 - fl_t - x_out4 - 8, (x_out4 + 8, y_f, z4), (1, 0, 0)))
    flink = flink.union(cyl(56, fl_t, (x_l1 - fl_t, y_f, z4), (1, 0, 0)))
    flink = flink.cut(cyl(20, x_l1 - x_out4 + 1, (x_out4 - 0.5, y_f, z4), (1, 0, 0)))
    flink = flink.cut(J4.W(J4.hub_cutter_local(8, keep=8)))
    for k in range(r4["out_n"]):     # hex-key access to J4 output bolts through the tip flange
        a = math.radians(360 * k / r4["out_n"])
        flink = flink.cut(cyl(P.head_d(r4["out_bolt"]) + 1.0, fl_t + 1, (x_l1 - fl_t - 0.5, y_f + r4["out_pcd"] / 2 * math.sin(a),
                                                                       z4 + r4["out_pcd"] / 2 * math.cos(a)), (1, 0, 0)))
    wpts = [(y_f + 22 * math.cos(math.radians(45 + 90 * k)), z4 + 22 * math.sin(math.radians(45 + 90 * k))) for k in range(4)]
    for yy, zz in wpts:
        flink = flink.cut(cyl(P.fast["tap"]["M4"], fl_t + 1, (x_l1 - fl_t - 0.5, yy, zz), (1, 0, 0)))
    B.add(Part("M-FA-LINK", "Forearm link (J4 output), hollow", "metal", "link4", flink, "al6061",
               process="lathe from Ø60 bar + red anodise", maturity="L2", color=C_ANOD))

    _tube_shells(B, 28.0, x_out4 + 8.5, x_l1 - fl_t - 0.5, "link4", "P-FA-SHELL", "Forearm cover",
                 frame((0, y_f, z4), (1, 0, 0), (0, 0, 1)), flip_print=True)

    # ================================================================ wrist (J5) + J6
    r5 = P.reducer("J5")
    y_out5 = y_f + s["wrist_out_gap"]
    J5 = DriveModule("J5", (L3, y_out5, z4), (0, 1, 0), (1, 0, 0))
    _module_parts(B, J5, "link4", "link5")
    y_fix5 = y_out5 + r5["out_proj"] + r5["len"]
    ya1 = y_out5 - 10.0           # A/B joint plane
    col = (x_w0, x_w0 + 12.0)
    wa = box(col[0], col[1], y_f - 30, ya1, z4 - 30, z4 + 30)
    for yy, zz in wpts:
        wa = wa.cut(cyl(P.sleeve_d("M4"), 13, (col[0] - 0.5, yy, zz), (1, 0, 0)))
    wb = box(col[0], col[1], ya1, y_fix5 + pt, z4 - 30, z4 + 30)
    disc_d = J5.bell_flange_d + 4
    wb = wb.union(cyl(disc_d, pt, (L3, y_fix5, z4), (0, 1, 0)))
    wb = wb.union(box(col[0], L3, y_fix5, y_fix5 + pt, z4 - 30, z4 + 30))
    wb = wb.cut(J5.W(J5.plate_cutter_local()))
    joint_pts = [((col[0] + col[1]) / 2, z4 + dz) for dz in (-20, 20)]
    dowel_pts = [((col[0] + col[1]) / 2, z4 + dz) for dz in (-8, 8)]
    for xx, zz in joint_pts:
        wa = wa.cut(cyl(P.clear_d("M4"), ya1 - (y_f - 30) + 1, (xx, y_f - 30.5, zz), (0, 1, 0)))
        wb = wb.cut(cyl(P.clear_d("M4"), 14, (xx, ya1 - 0.5, zz), (0, 1, 0)))
        wb = wb.cut(box(xx - 3.6, xx + 3.6, ya1 + 10, ya1 + 13.4, zz - 4.0, zz + 4.0))   # M4 nut trap
    for xx, zz in dowel_pts:
        wa = wa.cut(cyl(P.fit["dowel"] - 0.1, 8.5, (xx, ya1 - 8, zz), (0, 1, 0)))
        wb = wb.cut(cyl(P.fit["dowel"] - 0.1, 8.5, (xx, ya1 - 0.5, zz), (0, 1, 0)))
    B.add(Part("P-WRIST-A", "Wrist housing A (forearm link -> joint)", "printed", "link4", wa, "pa_cf", "structural",
               print_rot=[("x", -90)], orient_note="Joint face (A/B) on bed", maturity="L2", color=C_PACF,
               notes="4x M4 into forearm link through steel sleeves; 2x M4 + 2x Ø4 dowel to B"))
    B.add(Part("P-WRIST-B", "Wrist housing B (J5 fixed side)", "printed", "link4", wb, "pa_cf", "structural",
               print_rot=[("x", -90)], orient_note="J5 plate face on bed (bore axis vertical)", maturity="L2", color=C_PACF))
    B.fasteners += [Fastener("ISO 4762 M4x16 12.9 + sleeve", 4, "forearm link -> wrist A"),
                    Fastener("ISO 4762 M4x60 12.9 + ISO 4032 nut", 2, "wrist A -> B"),
                    Fastener("ISO 8734 dowel 4x16 m6", 2, "wrist A -> B")]
    _motor_cover(B, J5, "P-J5-COVER", "link4")

    # J6: pancake NEMA17 + PG planetary, coaxial with J4 axis
    pg = P.cad["reducer"]["pg17"]
    m6 = P.motor("J6")
    fl = P.cad["flange"]
    x_flange = L3 + d6
    x_hub0 = x_flange - fl["t"] - 12.0
    x_gf = x_hub0 - 2.0
    x_g0 = x_gf - pg["len"]
    x_m0 = x_g0 - m6["length"]
    gear = cyl(pg["od"], pg["len"], (x_g0, y_f, z4), (1, 0, 0)).union(
        cyl(pg["out_shaft_d"], pg["out_shaft_l"], (x_gf, y_f, z4), (1, 0, 0)))
    B.add(Part("PUR-J6-PG", "J6 planetary 19.2:1 (PG19 envelope)", "purchased", "link5", gear, "steel",
               mass_kg=P.cat["stage"]["pg17_19"]["mass"], maturity="L1", color=C_RED))
    sd = m6["side"]
    mot6 = box(x_m0, x_g0, y_f - sd / 2, y_f + sd / 2, z4 - sd / 2, z4 + sd / 2).edges("|X").chamfer(3.5)
    B.add(Part("PUR-J6-MOTOR", f"J6 motor ({m6['id']})", "purchased", "link5", mot6, "steel",
               mass_kg=m6["mass"], maturity="L1", color=C_MOTOR))
    sweep6 = math.hypot(L3 - x_m0, sd / 2)
    B.check("J6 motor clears wrist housing during J5 rotation", L3 - sweep6 - cl >= col[1],
            f"motor rear sweep r = {sweep6:.1f}; housing at {L3 - col[1]:.1f} from J5 axis")

    # cradle (J5 output -> J6)
    cy0, cy1 = y_out5 - 8.0, y_out5
    cr = cyl(60, 8, (L3, cy0, z4), (0, 1, 0))
    cr = cr.union(box(L3, x_gf + pt, cy0, cy1, z4 - 20, z4 + 20))
    gp_y0 = y_f - sd / 2 - 2
    cr = cr.union(box(x_gf, x_gf + pt, gp_y0, cy1, z4 - 24, z4 + 24))
    cr = cr.cut(J5.W(J5.hub_cutter_local(8, keep=5)))
    cr = cr.cut(cyl(22.2, pt + 1, (x_gf - 0.5, y_f, z4), (1, 0, 0)))
    for k in range(pg["face_n"]):
        a = math.radians(45 + 360 * k / pg["face_n"])
        cr = cr.cut(cyl(P.clear_d(pg["face_bolt"]), pt + 1,
                        (x_gf - 0.5, y_f + pg["face_pcd"] / 2 * math.cos(a), z4 + pg["face_pcd"] / 2 * math.sin(a)), (1, 0, 0)))
    B.check("J6 motor clears cradle", cy0 - (y_f + sd / 2) >= 2.0, f"gap {cy0 - (y_f + sd / 2):.1f} mm")
    B.add(Part("P-J6-CRADLE", "J6 cradle (J5 output -> J6 gearbox)", "printed", "link5", cr, "pa_cf", "structural",
               print_rot=[("x", -90)], orient_note="J5 interface face on bed", maturity="L2", color=C_PACF,
               notes="verify by FEA: 1.7 Nm J5 + payload bending"))
    B.fasteners += [Fastener("ISO 4762 M3x10 12.9", 4, "PG gearbox -> cradle")]

    # tool flange ISO 9409-1-31.5-4-M5
    tf = cyl(fl["od"], fl["t"], (x_flange - fl["t"], y_f, z4), (1, 0, 0))
    tf = tf.union(cyl(18, x_flange - fl["t"] - x_hub0, (x_hub0, y_f, z4), (1, 0, 0)))
    tf = tf.cut(cyl(pg["out_shaft_d"], x_flange - x_hub0 + 1, (x_hub0 - 0.5, y_f, z4), (1, 0, 0)))
    tf = tf.cut(cyl(fl["pilot_d"], fl["pilot_depth"], (x_flange - fl["pilot_depth"], y_f, z4), (1, 0, 0)))
    for k in range(fl["n"]):
        a = math.radians(45 + 360 * k / fl["n"])
        tf = tf.cut(cyl(P.fast["tap"][fl["bolt"]], fl["t"] + 1,
                        (x_flange - fl["t"] - 0.5, y_f + fl["pcd"] / 2 * math.cos(a), z4 + fl["pcd"] / 2 * math.sin(a)), (1, 0, 0)))
    tf = tf.cut(cyl(fl["dowel_d"], 6, (x_flange - 6, y_f, z4 + fl["pcd"] / 2), (1, 0, 0)))
    B.add(Part("M-TOOL-FLANGE", "Tool flange ISO 9409-1-31.5-4-M5", "metal", "link6", tf, "al6061",
               process="lathe 6061, keyed/clamped to Ø8 shaft", maturity="L2", color=C_AL))

    # ================================================================ kinematics + global checks
    B.kin = dict(
        units="mm", home_pose="all joints 0; upper arm vertical, forearm horizontal",
        joints={
            "J1": dict(origin=[0, 0, T0], axis=[0, 0, 1], parent="base", child="link1"),
            "J2": dict(origin=[0, 0, H], axis=[0, 1, 0], parent="link1", child="link2"),
            "J3": dict(origin=[0, 0, z3], axis=[0, 1, 0], parent="link2", child="link3"),
            "J4": dict(origin=[x_out4, y_f, z4], axis=[1, 0, 0], parent="link3", child="link4"),
            "J5": dict(origin=[L3, y_f, z4], axis=[0, 1, 0], parent="link4", child="link5"),
            "J6": dict(origin=[x_gf, y_f, z4], axis=[1, 0, 0], parent="link5", child="link6"),
        },
        flange=[x_flange, y_f, z4], elbow_offset_y=y_f, wrist_centre=[L3, y_f, z4],
        D_BASE=a1, D_ELBOW=rise, L_BASE=H, L_ARM=L2, L_FOREARM=L3, L_WRIST=d6,
    )
    # D_BASE: everything carried by the turntable sits a1 ahead of the J1 axis
    if a1:
        for prt in B.parts:
            if prt.link != "base" and prt.pid != "M-TURNTABLE":
                prt.shape = prt.shape.translate((a1, 0, 0))
        for jn in ("J2", "J3", "J4", "J5", "J6"):
            B.kin["joints"][jn]["origin"][0] += a1
        B.kin["flange"][0] += a1
        B.kin["wrist_centre"][0] += a1
    B.check("Spherical wrist: J4, J5, J6 axes intersect", True, f"wrist centre ({L3 + a1:.1f}, {y_f:.1f}, {z4:.1f}); D_ELBOW {rise:.0f}, D_BASE {a1:.0f} mm")
    B.check("Reach J2 axis -> flange equals arm.toml", abs((z3 - H) + x_flange - P.reach) < 1e-6,
            f"L2 + L3 + d6 = {(z3 - H) + x_flange:.2f} mm")
    B.check("Base height arm.toml consistent with J1 stack + hub sweep", H >= T0 + tt + hub_sweep + cl,
            f"needs >= {T0 + tt + hub_sweep + cl:.1f} mm, have {H:.1f}")
    return B


# --------------------------------------------------------------------------- #
def _module_parts(B: Build, M: DriveModule, fixed_link: str, out_link: str):
    j, r, m = M.j, M.red, M.mot
    sid, st = P.stage(j)
    did, d = P.drive(j)
    B.add(Part(f"PUR-{j}-UNIT", f"{j} strain-wave unit, size {r['key'][2:]} ({sid})", "purchased", fixed_link,
               M.W(M.reducer_local()), "steel", mass_kg=st["mass"], maturity="L1", color=C_RED,
               notes="ASSUMED envelope; replace with vendor drawing (A1)"))
    B.add(Part(f"PUR-{j}-MOTOR", f"{j} motor ({did}: {d['name']})", "purchased", fixed_link,
               M.W(M.motor_local()), "steel", mass_kg=d["mass"], maturity="L1", color=C_MOTOR))
    B.add(Part(f"P-{j}-BELL", f"{j} motor bell ({m['frame']} -> unit {r['key'][2:]})", "printed", fixed_link,
               M.W(M.bell_local()), "pa_cf", "structural", print_rot=_rot_to_local_z(M.zdir),
               orient_note="Flange face on bed, axis vertical (bores print round; no supports)",
               maturity="L2", color=C_PACF, notes="fixed-ring bolts through steel sleeves"))
    B.fasteners.extend(M.fasteners())


def _rot_to_local_z(zdir):
    """Rotations taking the module axis (world zdir) to world +Z, flange down."""
    x, y, z = zdir
    if z > 0.5:
        return []
    if z < -0.5:
        return [("x", 180)]
    if y > 0.5:
        return [("x", 90)]
    if y < -0.5:
        return [("x", -90)]
    if x > 0.5:
        return [("y", -90)]
    return [("y", 90)]


def _foot_holes(wp, yc, z0, t):
    for xx in (-32, 32):
        wp = wp.cut(cyl(P.clear_d("M5"), t + 1, (xx, yc, z0 - 0.5)))
    return wp


def _motor_cover(B: Build, M: DriveModule, pid: str, link: str):
    """Segmented ASA cover sliding over the bell flange rim; each segment ≤ 96 mm long."""
    r_in = M.bell_flange_d / 2 + 0.3
    w = P.s["shell_wall"]
    z_start = M.z_plate1 + 2.0
    z_end = M.motor_end + 3.0 + w
    L = z_end - z_start
    n = max(1, math.ceil(L / 92.0))
    seg = L / n
    lip = 5.0
    for k in range(n):
        a = z_start + k * seg
        b = a + seg
        c = tube(2 * (r_in + w), 2 * r_in, b - a, (0, 0, a))
        if k > 0:   # spigot into previous segment
            c = c.union(tube(2 * r_in - 0.3, 2 * (r_in - 2.0), lip, (0, 0, a - lip)))
        if k == n - 1:
            c = c.union(cyl(2 * (r_in + w), w, (0, 0, b - w)))
        if k == 0:
            for ang in (0, 120, 240):
                t = math.radians(ang)
                c = c.cut(cyl(P.clear_d("M3"), 2 * w + 2, ((r_in - 2) * math.cos(t), (r_in - 2) * math.sin(t), a + 3.5),
                              (math.cos(t), math.sin(t), 0)))
        B.add(Part(f"{pid}-{k + 1}" if n > 1 else pid, f"{M.j} motor cover segment {k + 1}/{n}", "printed", link,
                   M.W(c), "asa", "shell", print_rot=_rot_to_local_z(M.zdir),
                   orient_note="Open end on bed" if k < n - 1 else "Closed end up",
                   maturity="L2", color=C_ASA, notes="3x M3 radial into heat-set inserts in bell rim (segment 1)"))
    B.fasteners.append(Fastener("ISO 7380 M3x6 button + M3 heat-set insert", 3, f"{M.j} cover"))


def _tube_shells(B: Build, tube_od: float, z0: float, z1: float, link: str, pid: str = "P-UA-SHELL",
                 desc: str = "Upper-arm cover", loc: cq.Location | None = None, flip_print: bool = False):
    """Dark 'pill' clamshell cover around a link tube, with an internal cable channel.
    Built along local Z (tube axis), split on the local XZ plane, sections <= 96 mm."""
    gap, w = P.s["shell_gap"], P.s["shell_wall"]
    cw, cd = P.s["cable_channel"]
    rc = P.s["shell_corner_r"]
    r_i = tube_od / 2 + gap
    r_o = r_i + w
    x_back, x_front = -(r_i + cd + w) - 5.0, r_o + 6.0     # thickened ends carry the split screws
    half_y = max(r_o, cw / 2 + w)
    L = z1 - z0
    n = max(1, math.ceil(L / 96.0))
    seg = L / n
    for k in range(n):
        a = z0 + k * seg
        prof = box(x_back, x_front, -half_y, half_y, a, a + seg).edges("|Z").fillet(min(rc, half_y - 0.5))
        prof = prof.cut(cyl(2 * r_i, seg + 1, (0, 0, a - 0.5)))
        prof = prof.cut(box(-(r_i + cd), -r_i + 2, -cw / 2, cw / 2, a - 0.5, a + seg + 0.5))   # cable channel
        for zz in (a + seg * 0.25, a + seg * 0.75):
            for xs in (x_front - 3.8, x_back + 3.8):
                prof = prof.cut(cyl(P.clear_d("M3"), 2 * half_y + 2, (xs, -half_y - 1, zz), (0, 1, 0)))
        for side, sgn in (("L", 1), ("R", -1)):
            half = prof.intersect(box(-80, 80, 0 if sgn > 0 else -80, 80 if sgn > 0 else 0, a - 1, a + seg + 1))
            if loc is not None:
                half = placed(half, loc)
            rot = [("x", (-90 if flip_print else 90) * sgn)]
            B.add(Part(f"{pid}-{k + 1}{side}", f"{desc} section {k + 1}/{n}, half {side}", "printed", link,
                       half, "asa", "shell", print_rot=rot, orient_note="Split face on bed",
                       maturity="L2", color=C_SHELL, notes="pill profile, internal cable channel; 2x M3 across split per end"))
    B.fasteners.append(Fastener("ISO 4762 M3x25 + heat-set insert", 4 * n, f"{desc} halves"))


def _base_quadrant_sq(half, wall, ch, window, z0, z1):
    """One quarter of the square chamfered base housing (identical x4).
    Tongue on the y=0 seam, groove on the x=0 seam; one recessed window per outer face."""
    t = ch * math.tan(math.radians(22.5))
    outer = (cq.Workplane("XY").workplane(offset=z0)
             .polyline([(0, 0), (half, 0), (half, half - ch), (half - ch, half), (0, half)]).close().extrude(z1 - z0))
    hi = half - wall
    inner = (cq.Workplane("XY").workplane(offset=z0 - 1)
             .polyline([(-1, -1), (hi, -1), (hi, hi - ch + t), (hi - ch + t, hi), (-1, hi)]).close().extrude(z1 - z0 + 2))
    q = outer.cut(inner)
    q = q.union(box(hi + 1.0, half - 1.0, -1.5, 0.01, z0 + 10, z1 - 6))           # tongue
    q = q.cut(box(-0.01, 1.7, hi + 0.8, half - 0.8, z0 + 9, z1 - 5))              # groove
    ww, wh, wc, wd = window
    yc = (half - ch) / 2
    zc = (z0 + z1) / 2 + 3
    pts = [(yc - ww / 2, zc - wh / 2), (yc + ww / 2, zc - wh / 2), (yc + ww / 2, zc + wh / 2 - wc),
           (yc + ww / 2 - wc, zc + wh / 2), (yc - ww / 2, zc + wh / 2)]
    win = cq.Workplane("YZ", origin=(half - wd, 0, 0)).polyline(pts).close().extrude(wd + 1)
    q = q.cut(win).cut(win.mirror(mirrorPlane=(1, -1, 0)))
    for cx, cy in ((hi - 7, 0.32 * half), (0.32 * half, hi - 7)):
        q = q.union(cyl(16, 4, (cx, cy, z0)).cut(cyl(P.clear_d("M4"), 5, (cx, cy, z0 - 0.5))))
    q = q.cut(box(hi - 1, half + 1, 3, 21, z0 - 1, z0 + 12))                      # cable 'mouse hole'
    return q
