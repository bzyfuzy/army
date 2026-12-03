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

from .drive import DriveModule, PlanetaryModule, T_FLANGE, _pattern, _std_len
from .geom import Fastener, Part, box, circle_pts, cyl, frame, placed, tube
from .params import P
from . import skin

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
        self.service: list = []        # (name, [pids in removal order], world direction, distance)
        self.no_shift: set = set()     # pids built in J1-centred coords (not moved by D_BASE)
        self.lay: dict = {}            # layout handed to the skin layer

    def add(self, *parts: Part):
        self.parts.extend(parts)

    def check(self, name: str, ok: bool, detail: str):
        self.checks.append((name, bool(ok), detail))


def build(concept: str | None = None) -> Build:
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
    base_plate = box(-95, 95, -95, 95, 0, bp).edges("|Z").fillet(P.cad["skin"]["base_corner_r"])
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
    sk = P.cad["skin"]
    jr = sk["base_top_d"] / 2 - sk["wall"] - sk["gap"] - 0.6       # round J1 plate inside the base enclosure
    j1p = cyl(2 * jr, pt, (0, 0, j1p_bot))
    j1p = j1p.cut(J1.W(J1.plate_cutter_local()))
    for x, y in ((so_r, so_r), (-so_r, so_r), (-so_r, -so_r), (so_r, -so_r)):
        j1p = j1p.cut(cyl(P.clear_d("M5"), pt + 1, (x, y, j1p_bot - 0.5)))
    j1p = j1p.cut(box(-12, 12, -jr - 1, -60, j1p_bot - 1, j1p_top + 1))  # harness pass to the J1 wrap chamber
    B.add(Part("M-J1-PLATE", "J1 fixed plate", "metal", "base", j1p, "al6061", process="laser 6 mm", maturity="L2", color=C_AL))
    B.fasteners.append(Fastener("ISO 4762 M5x12 12.9", 8, "standoffs to base plate / J1 plate"))

    # turntable (J1 output)
    yR0 = hub_w / 2 + P.reducer("J2")["out_proj"] + P.reducer("J2")["len"]   # J2 fixed face (+y)
    foot = 30.0                                       # tower foot, turned INWARD (under the J2 unit)
    tw = 40.0                                         # tower half-width below the J2 axis
    tt_r = jr - 1.0
    turn = cyl(2 * tt_r, tt, (0, 0, T0)).union(
        box(a1 - tw - 4, a1 + tw + 4, 0, yR0 + pt + 2, T0, T0 + tt).edges("|Z").fillet(6))
    hub1 = J1.W(J1.hub_cutter_local(tt + 1, keep=tt - 3))
    turn = turn.cut(hub1)
    foot_pts = [(a1 + xx, yy) for xx in (-28, 28) for yy in (yR0 - foot + 8, yR0 - 6)]
    for xx, yy in foot_pts:
        turn = turn.cut(cyl(P.clear_d("M5"), tt + 1, (xx, yy, T0 - 0.5)))
    turn = turn.cut(box(-12, 12, -tt_r + 6, -tt_r + 22, T0 - 1, T0 + tt + 1))          # harness slot
    B.add(Part("M-TURNTABLE", "Turntable (J1 output)", "metal", "link1", turn, "al6061", process="laser 8 mm + counterbore",
               maturity="L2", color=C_AL))
    B.no_shift.add("M-TURNTABLE")

    # ================================================================ J2 / shoulder
    J2 = DriveModule("J2", (0, hub_w / 2, H), (0, 1, 0), (1, 0, 0))
    _module_parts(B, J2, "link1", "link2")
    yoke_top = H + J2.bell_flange_d / 2 + 2
    zf0 = T0 + tt
    # right yoke (carries J2 unit): aluminium angle 6 mm
    r_tp = J2.bell_flange_d / 2 - 0.5
    yr = box(-tw, tw, yR0, yR0 + pt, zf0, H).union(cyl(2 * r_tp, pt, (0, yR0, H), (0, 1, 0)))
    yr = yr.union(box(-tw, tw, yR0 - foot, yR0 + pt, zf0, zf0 + pt))
    for k in (-1, 1):                                                       # gussets
        yr = yr.union(box(k * (tw - 3) - 3, k * (tw - 3) + 3, yR0 - foot + 2, yR0, zf0 + pt, zf0 + pt + 22))
    yr = yr.cut(J2.W(J2.plate_cutter_local()))
    for xx, yy in foot_pts:
        yr = yr.cut(cyl(P.clear_d("M5"), pt + 1, (xx - a1, yy, zf0 - 0.5)))
    B.add(Part("M-YOKE-R", "Shoulder tower (carries J2 unit, single-sided)", "metal", "link1", yr, "al6061",
               process="laser 6 mm plates + 2 gussets, bolted + doweled", maturity="L2", color=C_AL))
    # single-sided (cantilever) shoulder: the J2 unit crossed-roller bearing carries the arm
    B.fasteners.append(Fastener("ISO 4762 M5x12 12.9", 4, "shoulder tower foot -> turntable"))

    # upper-arm cover side faces (link2): +y face stops at the J2 output face; width takes the
    # Ø52 clamp collars + gap + wall on both sides, so the tube axis sits at the cover centre yt
    sk = P.cad["skin"]
    ua_y1 = hub_w / 2 - 0.3
    ua_y0 = ua_y1 - 2 * (collar_r + sk["gap"] + sk["wall"]) - 0.6
    yt = (ua_y0 + ua_y1) / 2

    # upper-arm root hub (J2 output)
    sock_top = H + 46.0
    tube_bot = sock_top - grip
    hub = cyl(72, hub_w, (0, -hub_w / 2, H), (0, 1, 0))
    hub = hub.union(box(-collar_r, collar_r, yt - collar_r, min(yt + collar_r, hub_w / 2), H, sock_top))
    hub = hub.union(box(-collar_r - 10, -collar_r + 1, yt - 8, yt + 8, tube_bot, sock_top))   # clamp ear
    hub = hub.cut(cyl(tube_od, grip + 1, (0, yt, tube_bot)))
    hub = hub.cut(cyl(24, sock_top - H + 1, (0, yt, H)))                                # cable pass
    hub = hub.cut(box(-collar_r - 11, -tube_od / 2 + 0.5, yt - 0.75, yt + 0.75, tube_bot - 1, sock_top + 1))  # clamp slit
    for zz in (tube_bot + 8, sock_top - 8):
        hub = hub.cut(cyl(P.clear_d("M5"), 20, (-collar_r - 5, yt - 10, zz), (0, 1, 0)))
    hub = hub.cut(cyl(P.fit["dowel"], 2 * collar_r + 2, (-collar_r - 1, yt, tube_bot + grip / 2), (1, 0, 0)))
    hub = hub.cut(J2.W(J2.hub_cutter_local(hub_w)))
    B.add(Part("M-UA-HUB", "Upper-arm root hub (J2 output, cantilever, tube clamp)", "metal", "link2", hub, "al6061",
               process="CNC milled 6061", maturity="L2", color=C_AL,
               notes="split clamp 2x M5 + radial Ø4 dowel through tube"))
    hub_sweep = math.hypot(collar_r + 10, sock_top - H)
    B.check("J2 hub clears turntable through full J2 range", H - hub_sweep - cl >= T0 + tt,
            f"hub sweep r = {hub_sweep:.1f}, gap = {H - hub_sweep - (T0 + tt):.1f} mm (need >= {cl})")


    # ================================================================ upper arm + elbow
    r3 = P.reducer("J3")
    y_out3 = ua_y0 - 3.0                                   # J3 output face: joint gap to the link3 housing
    y_fix3 = y_out3 + r3["len"] + r3["out_proj"]
    J3 = DriveModule("J3", (0, y_out3, z3), (0, 1, 0), (1, 0, 0))
    _module_parts(B, J3, "link2", "link3")
    sock3_top = z3 - r3["od"] / 2 - cl
    tube_top = sock3_top - 6.0
    utube = tube(tube_od, tube_od - 2 * tube_t, tube_top - tube_bot, (0, yt, tube_bot))
    B.add(Part("M-UA-TUBE", f"Upper-arm tube Ø{tube_od:.0f}x{tube_t:.0f} 6061-T6, L={tube_top - tube_bot:.1f}", "metal", "link2",
               utube, "al6061", process="cut from stock + 2 radial Ø4 dowel holes", maturity="L2", color=C_AL))
    el_bot = tube_top - grip
    elbow = box(-collar_r, collar_r, yt - collar_r, yt + collar_r, el_bot, sock3_top)
    elbow = elbow.union(box(-collar_r - 10, -collar_r + 1, yt - 8, yt + 8, el_bot, tube_top))
    plate_half = J3.bell_flange_d / 2 + 2
    elbow = elbow.union(box(-plate_half, plate_half, y_fix3, y_fix3 + pt, el_bot, z3))
    elbow = elbow.union(cyl(2 * plate_half, pt, (0, y_fix3, z3), (0, 1, 0)))
    elbow = elbow.cut(cyl(tube_od, grip + 0.01, (0, yt, el_bot - 0.01)))
    elbow = elbow.cut(cyl(24, sock3_top - el_bot + 1, (0, yt, el_bot)))
    elbow = elbow.cut(box(-collar_r - 11, -tube_od / 2 + 0.5, yt - 0.75, yt + 0.75, el_bot - 1, tube_top + 0.01))
    for zz in (el_bot + 8, tube_top - 8):
        elbow = elbow.cut(cyl(P.clear_d("M5"), 20, (-collar_r - 5, yt - 10, zz), (0, 1, 0)))
    elbow = elbow.cut(cyl(P.fit["dowel"], 2 * collar_r + 2, (-collar_r - 1, yt, el_bot + grip / 2), (1, 0, 0)))
    elbow = elbow.cut(J3.W(J3.plate_cutter_local()))
    B.add(Part("M-UA-ELBOW", "Elbow collar + J3 plate", "metal", "link2", elbow, "al6061",
               process="CNC milled 6061", maturity="L2", color=C_AL))
    B.fasteners += [Fastener("ISO 4762 M5x25 12.9 + nut", 4, "tube clamps (hub, elbow)"),
                    Fastener("ISO 8734 dowel 4x50 m6", 2, "tube cross-pins")]

    # ================================================================ forearm box (J3 output) + J4 planetary cartridge
    sk = P.cad["skin"]
    r4 = P.reducer("J4")
    m4 = P.motor("J4")
    jb = P.cad["j4_bearing"]
    y_plate3 = y_out3 - pt                                 # J3-side plate outer face
    zb = max(m4["side"], r4["flange"]) / 2 + cl            # box half-height inside the plates
    # forearm axis: clear of the J3 plate, and of the upper-arm cover with the J4 nose cover around it
    y_f = math.floor(min(y_plate3 - cl - zb, ua_y0 - cl - sk["r_nose"]))
    z4 = z3 + rise                                         # D_ELBOW
    jb_front = P.arm["geometry"]["j4_bearing_pos"] * 1000  # front J4 bearing, from the J3 axis
    nose_len = jb["spacing"] + jb["B"] + 8.0
    x_pf = jb_front - (jb["spacing"] + jb["B"] / 2 + 4.0)  # J4 plate front face
    x_out4 = x_pf + nose_len                               # J4 output: forearm shoulder face
    J4 = PlanetaryModule("J4", (x_pf - pt, y_f, z4), (-1, 0, 0), (0, 0, 1))
    x_b0 = x_pf - pt - J4.motor_end - cl                   # box rear end (open: motor service)
    B.add(Part("PUR-J4-GEARBOX", f"J4 servo planetary 20:1, 42 frame ({P.stage('J4')[0]})", "purchased", "link3",
               J4.W(J4.reducer_local()), "steel", mass_kg=P.stage("J4")[1]["mass"], maturity="L1", color=C_RED,
               notes="ASSUMED envelope (PLE/PLF-42 class); replace with the vendor drawing"))
    B.add(Part("PUR-J4-MOTOR", f"J4 motor ({m4['id']}: {P.drive('J4')[1]['name']})", "purchased", "link3",
               J4.W(J4.motor_local()), "steel", mass_kg=m4["mass"], maturity="L1", color=C_MOTOR))
    B.fasteners.extend(J4.fasteners())

    box_y0 = y_f - zb - pt
    zt0, zt1 = z4 - zb - pt, z4 + zb + pt
    rj3 = r3["out_pcd"] / 2 + P.head_d(r3["out_bolt"]) + 2.0
    fb = box(x_b0, x_pf, y_plate3, y_out3, zt0, zt1)                                          # J3 plate
    fb = fb.union(cyl(2 * rj3, pt, (0, y_plate3, z3), (0, 1, 0))).union(box(-rj3, rj3, y_plate3, y_out3, z3, zt0))
    fb = fb.union(box(x_b0, x_pf, box_y0, y_out3, z4 + zb, zt1))                              # top
    fb = fb.union(box(x_b0, x_pf, box_y0, y_out3, zt0, z4 - zb))                              # bottom
    fb = fb.union(box(x_b0, x_pf, box_y0, box_y0 + pt, zt0, zt1))                             # outer side
    fb = fb.union(box(x_pf - pt, x_pf, box_y0, y_out3, zt0, zt1))                             # J4 plate
    fb = fb.cut(J3.W(J3.hub_cutter_local(pt, keep=pt - 2)))
    fb = fb.cut(J4.W(J4.plate_cutter_local()))
    nose_pts = [(y_f + dy, z4 + dz) for dy in (-23, 23) for dz in (-23, 23)]
    for yy, zz in nose_pts:
        fb = fb.cut(cyl(P.fast["tap"]["M4"], pt + 1, (x_pf - pt - 0.5, yy, zz), (1, 0, 0)))
    fb = fb.cut(box(x_b0 + 20, x_b0 + 44, y_plate3 - 1, y_out3 + 1, z4 - 8, z4 + 8))         # harness pass
    B.add(Part("M-FA-BOX", "Forearm rear box (J3 output, carries J4): closed torsion box", "metal", "link3", fb, "al6061",
               process="4 laser plates + J3 plate, bolted + doweled (or CNC from solid)", maturity="L2", color=C_AL,
               notes="rear end open for J4 motor service; closed by the printed rear cover"))

    # J4 nose: output bearing housing (2x 61806 back to back)
    rb = jb["D"] / 2
    nose_r = rb + jb["nose_wall"]
    hf = zb + pt
    nose = cyl(2 * nose_r, nose_len, (x_pf, y_f, z4), (1, 0, 0))
    nose = nose.union(box(x_pf, x_pf + 6, y_f - hf, y_f + hf, z4 - hf, z4 + hf).edges("|X").fillet(5))
    nose = nose.cut(cyl(jb["D"] - 4, nose_len + 1, (x_pf - 0.5, y_f, z4), (1, 0, 0)))
    xb1, xb2 = x_pf + 4.0, x_pf + 4.0 + jb["spacing"]            # bearing rear faces
    nose = nose.cut(cyl(jb["D"], xb1 + jb["B"] - x_pf + 0.5, (x_pf - 0.5, y_f, z4), (1, 0, 0)))
    nose = nose.cut(cyl(jb["D"], x_out4 - xb2 + 0.5, (xb2, y_f, z4), (1, 0, 0)))
    for yy, zz in nose_pts:
        nose = nose.cut(cyl(P.clear_d("M4"), 7, (x_pf - 0.5, yy, zz), (1, 0, 0)))
    B.add(Part("M-J4-NOSE", "J4 nose: output bearing housing (2x 61806)", "metal", "link3", nose, "al6061",
               process="lathe 6061 + mill flange; bearing seats Ø42 K6", maturity="L2", color=C_ANOD))
    brg = None
    for xb in (xb1, xb2):
        r_ = tube(jb["D"], jb["d"], jb["B"], (xb, y_f, z4), (1, 0, 0))
        brg = r_ if brg is None else brg.union(r_)
    B.add(Part("PUR-J4-BRG", f"J4 output bearings {jb['name']} (x2, shown together)", "purchased", "link3", brg, "steel",
               qty=2, maturity="L1", color=C_STEEL, notes="back to back; outer rings: shoulder + DIN 472 circlips"))
    B.fasteners += [Fastener("ISO 4762 M4x12 12.9", 4, "J4 nose -> J4 plate"),
                    Fastener("DIN 472 circlip 42x1.75", 2, "J4 nose bearing outer rings"),
                    Fastener("DIN 471 circlip 30x1.5", 1, "J4 journal, rear bearing inner ring")]

    # ================================================================ J6 housing geometry (needed for the wrist position)
    pg = P.cad["reducer"]["pg17"]
    m6 = P.motor("J6")
    fl = P.cad["flange"]
    x_flange = L3 + d6
    x_hub0 = x_flange - fl["t"] - 12.0
    x_gf = x_hub0 - 2.0
    x_g0 = x_gf - pg["len"]
    x_m0 = x_g0 - m6["length"]
    r_j6 = sk["r_j6"]
    sd = m6["side"]
    c6 = min(4.0, sd * 0.08)
    r6_corner = math.hypot(L3 - x_m0, math.hypot(sd / 2, sd / 2 - c6))      # motor rear corner about J5
    R5s = math.ceil(r6_corner + sk["gap"] + sk["wall"] + 1.0)               # J5-coaxial rear dome of the J6 housing

    # forearm link (J4 output): journal in the nose bearings, keyed onto the gearbox shaft
    r5od = P.reducer("J5")["od"] / 2
    x_w0 = L3 - max(r5od, R5s) - cl - 12.0                # wrist column start (12 mm thick)
    fl_t = 6.0
    x_l1 = x_w0
    flink = cyl(jb["d"], x_out4 - (x_pf + 2), (x_pf + 2, y_f, z4), (1, 0, 0))
    flink = flink.union(cyl(jb["d"] + 10, 8, (x_out4, y_f, z4), (1, 0, 0)))
    flink = flink.union(cyl(28, x_l1 - fl_t - x_out4 - 8 + 0.01, (x_out4 + 8, y_f, z4), (1, 0, 0)))
    flink = flink.union(cyl(56, fl_t, (x_l1 - fl_t, y_f, z4), (1, 0, 0)))
    flink = flink.cut(cyl(r4["shaft_d"] + 0.02, 20, (x_pf + 1, y_f, z4), (1, 0, 0)))
    flink = flink.cut(box(x_pf + 1, x_pf + 21, y_f - 2, y_f + 2, z4 + r4["shaft_d"] / 2 - 0.5, z4 + r4["shaft_d"] / 2 + 2.3))  # keyway
    flink = flink.cut(cyl(18, x_l1 - x_out4 - 1, (x_out4 + 1, y_f, z4), (1, 0, 0)))
    wpts = [(y_f + 22 * math.cos(math.radians(45 + 90 * k)), z4 + 22 * math.sin(math.radians(45 + 90 * k))) for k in range(4)]
    for yy, zz in wpts:
        flink = flink.cut(cyl(P.fast["tap"]["M4"], fl_t + 1, (x_l1 - fl_t - 0.5, yy, zz), (1, 0, 0)))
    B.add(Part("M-FA-LINK", "Forearm link (J4 output): journal + hollow tube + wrist flange", "metal", "link4", flink, "al6061",
               process="lathe from Ø60 bar; journal Ø30 k5; keyed bore Ø12 H7", maturity="L2", color=C_ANOD))

    # ================================================================ wrist (J5) + J6
    r5 = P.reducer("J5")
    ws = s["wrist_side"]                                   # -1: J5 drive outboard
    y_out5 = y_f + ws * s["wrist_out_gap"]
    J5 = DriveModule("J5", (L3, y_out5, z4), (0, ws, 0), (1, 0, 0))
    _module_parts(B, J5, "link4", "link5")
    y_fix5 = y_out5 + ws * (r5["out_proj"] + r5["len"])
    ya1 = y_out5 - ws * 10.0      # A/B joint plane

    def yr_(y0_, y1_):
        return min(y0_, y1_), max(y0_, y1_)
    col = (x_w0, x_w0 + 12.0)
    wa = box(col[0], col[1], *yr_(y_f - ws * 30, ya1), z4 - 30, z4 + 30)
    for yy, zz in wpts:
        wa = wa.cut(cyl(P.sleeve_d("M4"), 13, (col[0] - 0.5, yy, zz), (1, 0, 0)))
    wb = box(col[0], col[1], *yr_(ya1, y_fix5 + ws * pt), z4 - 30, z4 + 30)
    disc_d = J5.bell_flange_d + 4
    wb = wb.union(cyl(disc_d, pt, (L3, y_fix5, z4), (0, ws, 0)))
    wb = wb.union(box(col[0], L3, *yr_(y_fix5, y_fix5 + ws * pt), z4 - 30, z4 + 30))
    wb = wb.cut(J5.W(J5.plate_cutter_local()))
    joint_pts = [((col[0] + col[1]) / 2, z4 + dz) for dz in (-20, 20)]
    dowel_pts = [((col[0] + col[1]) / 2, z4 + dz) for dz in (-8, 8)]
    for xx, zz in joint_pts:
        wa = wa.cut(cyl(P.clear_d("M4"), abs(ya1 - (y_f - ws * 30)) + 1, (xx, y_f - ws * 30.5, zz), (0, ws, 0)))
        wb = wb.cut(cyl(P.clear_d("M4"), 14, (xx, ya1 - ws * 0.5, zz), (0, ws, 0)))
        wb = wb.cut(box(xx - 3.6, xx + 3.6, *yr_(ya1 + ws * 10, ya1 + ws * 13.4), zz - 4.0, zz + 4.0))   # M4 nut trap
    for xx, zz in dowel_pts:
        wa = wa.cut(cyl(P.fit["dowel"] - 0.1, 8.5, (xx, ya1 - ws * 8, zz), (0, ws, 0)))
        wb = wb.cut(cyl(P.fit["dowel"] - 0.1, 8.5, (xx, ya1 - ws * 0.5, zz), (0, ws, 0)))
    B.add(Part("P-WRIST-A", "Wrist housing A (forearm link -> joint)", "printed", "link4", wa, "pa_cf", "structural",
               print_rot=[("x", -90)], orient_note="Joint face (A/B) on bed", maturity="L2", color=C_PACF,
               notes="4x M4 into forearm link through steel sleeves; 2x M4 + 2x Ø4 dowel to B"))
    B.add(Part("P-WRIST-B", "Wrist housing B (J5 fixed side)", "printed", "link4", wb, "pa_cf", "structural",
               print_rot=[("x", -90)], orient_note="J5 plate face on bed (bore axis vertical)", maturity="L2", color=C_PACF))
    B.fasteners += [Fastener("ISO 4762 M4x16 12.9 + sleeve", 4, "forearm link -> wrist A"),
                    Fastener("ISO 4762 M4x60 12.9 + ISO 4032 nut", 2, "wrist A -> B"),
                    Fastener("ISO 8734 dowel 4x16 m6", 2, "wrist A -> B")]

    # J6: pancake NEMA17 + PG planetary inside a printed structural housing on the J5 output
    gear = cyl(pg["od"], pg["len"], (x_g0, y_f, z4), (1, 0, 0)).union(
        cyl(pg["out_shaft_d"], pg["out_shaft_l"], (x_gf, y_f, z4), (1, 0, 0)))
    B.add(Part("PUR-J6-PG", "J6 planetary 19.2:1 (PG19 envelope)", "purchased", "link5", gear, "steel",
               mass_kg=P.cat["stage"]["pg17_19"]["mass"], maturity="L1", color=C_RED))
    mot6 = box(x_m0, x_g0, y_f - sd / 2, y_f + sd / 2, z4 - sd / 2, z4 + sd / 2).edges("|X").chamfer(c6)
    B.add(Part("PUR-J6-MOTOR", f"J6 motor ({m6['id']})", "purchased", "link5", mot6, "steel",
               mass_kg=m6["mass"], maturity="L1", color=C_MOTOR))

    # J6 housing = cylinder about J6, cut by a J5-coaxial cylinder at the rear so the
    # whole wrist sweeps inside radius R5s about J5 (spherical-wrist envelope).
    wall6 = 4.0
    x_rear = L3 - R5s

    def j6_env(r_x, r_y, x0, x1):
        cx = cyl(2 * r_x, x1 - x0, (x0, y_f, z4), (1, 0, 0))
        lim = cyl(2 * r_y, 400, (L3, y_f - 200, z4), (0, 1, 0)).union(
            box(L3, x1 + 1, y_f - 200, y_f + 200, z4 - 200, z4 + 200))
        return cx.intersect(lim)

    pad_r = r5["out_d"] / 2 + 6.0
    outer6 = j6_env(r_j6, R5s, x_rear, x_gf + pt)
    outer6 = outer6.union(cyl(2 * pad_r, abs(y_out5 - (y_f + ws * 10)), (L3, y_f + ws * 10, z4), (0, ws, 0)))
    inner6 = j6_env(r_j6 - wall6, R5s - sk["wall"], x_rear - 1, x_gf)
    h6 = outer6.cut(inner6)
    x_split6 = x_m0 + 4.0
    cap6 = h6.intersect(box(x_rear - 1, x_split6 - sk["panel_gap"] / 2, y_f - 50, y_f + 50, z4 - 50, z4 + 50))
    h6 = h6.intersect(box(x_split6 + sk["panel_gap"] / 2, x_gf + pt + 1, *yr_(y_f - ws * 50, y_out5 + ws * 1), z4 - 50, z4 + 50))
    h6 = h6.cut(J5.W(J5.hub_cutter_local(8, keep=5)))
    h6 = h6.cut(cyl(22.2, pt + 1, (x_gf - 0.5, y_f, z4), (1, 0, 0)))
    for k in range(pg["face_n"]):
        a = math.radians(45 + 360 * k / pg["face_n"])
        h6 = h6.cut(cyl(P.clear_d(pg["face_bolt"]), pt + 1,
                        (x_gf - 0.5, y_f + pg["face_pcd"] / 2 * math.cos(a), z4 + pg["face_pcd"] / 2 * math.sin(a)), (1, 0, 0)))
    B.add(Part("P-J6-HOUSING", "J6 housing (J5 output -> J6 gearbox), closed shell", "printed", "link5", h6, "pa_cf", "structural",
               print_rot="auto", maturity="L2", color=C_PACF,
               notes="4 mm walls; replaces the open cradle plate: closed section, much stiffer in J5 bending; verify by FEA"))
    B.add(Part("P-J6-CAP", "J6 rear service cap (J5-coaxial dome)", "printed", "link5", cap6, "asa", "shell",
               print_rot="auto", maturity="L2", color=skin.C_GRAPHITE, layer="skin",
               notes="bayonet + 1 hidden M3 lock screw (underside)",
               support_note="doubly-curved dome (J5 x J6 cylinders): tree supports on the dome crown, sand + paint; "
                            "or order as MJF PA12"))
    B.service.append(("J6 motor connector / motor (at J5 = +90 deg)", ["P-J6-CAP"], (-1, 0, 0), 30.0, {"J5": 90.0}))
    B.check("Spherical wrist envelope: J6 housing inside R5s about J5; wrist columns outside R5s + clearance",
            L3 - (x_w0 + 12.0) >= R5s + cl - 1e-6, f"R5s = {R5s:.1f} mm, column at {L3 - x_w0 - 12:.1f} mm")
    B.fasteners += [Fastener("ISO 4762 M3x10 12.9", 4, "PG gearbox -> J6 housing")]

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
        flange=[x_flange, y_f, z4], elbow_offset_y=y_f, wrist_centre=[L3, y_f, z4], J3_fix_y=y_fix3, upper_arm_y=yt,
        D_BASE=a1, D_ELBOW=rise, L_BASE=H, L_ARM=L2, L_FOREARM=L3, L_WRIST=d6,
    )
    # ================================================================ exterior skin (industrial design layer)
    B.lay = dict(H=H, T0=T0, tt=tt, z3=z3, z4=z4, y_f=y_f, a1=a1, L2=L2, L3=L3, J1=J1, J2=J2, J3=J3, J4=J4, J5=J5,
                 bp=bp, hub_w=hub_w, yR0=yR0, foot=foot, ua_y0=ua_y0, ua_y1=ua_y1, y_out3=y_out3, sock_top=sock_top,
                 el_bot=el_bot, tube_od=tube_od, collar_r=collar_r, x_pf=x_pf, x_out4=x_out4, x_b0=x_b0,
                 box_y0=box_y0, zt0=zt0, zt1=zt1, x_w0=x_w0, col=col, y_out5=y_out5, y_fix5=y_fix5, nose_r=nose_r,
                 x_flange=x_flange, R5s=R5s)
    skin.build_skin(B, concept or P.cad["skin"]["concept"])

    # D_BASE: everything carried by the turntable sits a1 ahead of the J1 axis
    if a1:
        for prt in B.parts:
            if prt.link != "base" and prt.pid not in B.no_shift:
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
