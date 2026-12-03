"""Lumped-mass worst-case model of the BZY-ARM.

Everything is derived from config/arm.toml + config/catalog.toml. No numbers
live in this file except physical constants and documented formulae.

Worst-case pose for J2/J3/J5 gravity: fully extended, horizontal, wrist
straight (maximises every lever simultaneously). J4 worst case: forearm
horizontal, J5 at 90 deg so the tool points sideways. J6 worst case: tool axis
horizontal with the payload CoM at its radial offset. J1: base tilted by
`base_tilt_deg`, arm extended.

Coriolis/centrifugal coupling is NOT included (speeds are low, ≤90 deg/s on the
major axes); full rigid-body inverse dynamics are verified later in MuJoCo
(sim/), which consumes the same parameters.
"""
from __future__ import annotations

import copy
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
DEG = math.pi / 180.0

# Kinematic-chain membership: an item on link L is distal to (moved by) joint J
# when L appears in DISTAL[J].
LINKS = ("base", "shoulder", "upper", "forearm_rear", "forearm", "wrist", "wrist2", "tool")
DISTAL = {
    "J1": {"shoulder", "upper", "forearm_rear", "forearm", "wrist", "wrist2", "tool"},
    "J2": {"upper", "forearm_rear", "forearm", "wrist", "wrist2", "tool"},
    "J3": {"forearm_rear", "forearm", "wrist", "wrist2", "tool"},
    "J4": {"forearm", "wrist", "wrist2", "tool"},
    "J5": {"wrist2", "tool"},
    "J6": {"tool"},
}


def load(path: Path) -> dict:
    with open(path, "rb") as f:
        return tomllib.load(f)


# --------------------------------------------------------------------------- #
@dataclass
class Item:
    name: str
    m: float          # kg
    link: str
    x: float          # CoM position along the extended arm from J2 axis [m]
    length: float = 0.0   # distributed length along x (rod) for inertia
    note: str = ""


@dataclass
class Drivetrain:
    joint: str
    drive_id: str
    stage_id: str
    drive: dict
    stage: dict

    @property
    def ratio_ext(self) -> float:
        return self.stage["ratio"]

    @property
    def ratio_total(self) -> float:
        return self.drive["ratio"] * self.stage["ratio"]

    @property
    def mass(self) -> float:
        return self.drive["mass"] + self.stage["mass"]

    @property
    def price(self) -> float:
        return self.drive["price_usd"] + self.stage["price_usd"]

    @property
    def cont_torque(self) -> float:
        s = self.stage
        return min(self.drive["rated_torque"] * s["ratio"] * s["efficiency"], s["rated_torque"])

    @property
    def peak_torque(self) -> float:
        s = self.stage
        return min(self.drive["peak_torque"] * s["ratio"] * s["efficiency"], s["peak_torque"])

    @property
    def speed_dps(self) -> float:
        return self.drive["max_speed_rpm"] * 6.0 / self.stage["ratio"]

    @property
    def reflected_inertia(self) -> float:
        return self.drive["rotor_inertia"] * self.ratio_total ** 2

    @property
    def stiffness(self) -> float:
        k_drive = self.drive["stiffness"] * self.stage["ratio"] ** 2
        return 1.0 / (1.0 / self.stage["stiffness"] + 1.0 / k_drive)

    @property
    def backlash_rad(self) -> float:
        b = self.stage["backlash_arcmin"] + self.drive["backlash_arcmin"] / self.stage["ratio"]
        return b / 60.0 * DEG

    @property
    def brake_hold(self) -> float:
        """Brake holding torque at joint output (brake sits on motor shaft).
        Efficiency is NOT credited when back-driven; take ratio only, then a
        conservative 0.9 factor for back-driving losses that may be absent."""
        if not self.drive.get("brake"):
            return 0.0
        return self.drive["brake_torque"] * self.ratio_total * 0.9

    @property
    def printed(self) -> bool:
        return bool(self.stage.get("printed"))

    @property
    def unverified(self) -> list[str]:
        out = []
        for tag, d in (("drive", self.drive), ("stage", self.stage)):
            if d.get("status", "unverified") != "verified":
                out.append(f"{tag}:{d.get('status')}")
        return out

    def compatible(self) -> bool:
        return self.drive["frame"] in self.stage["fits"]


# --------------------------------------------------------------------------- #
class ArmModel:
    def __init__(self, arm: dict, catalog: dict):
        self.arm = arm
        self.cat = catalog
        r = arm["requirements"]
        g = arm["geometry"]
        self.g = r["g"]
        self.reach = r["reach"]
        self.d6 = g["wrist_length"]
        span = self.reach - self.d6
        if span <= 0.1:
            raise ValueError("reach too small for wrist length")
        self.L2 = span * g["upper_arm_share"]
        self.L3 = span - self.L2
        self.x3 = self.L2                     # J3 axis
        self.x5 = self.L2 + self.L3           # J5 axis / wrist centre
        self.xf = self.x5 + self.d6           # flange face
        self.xp = self.xf + r["payload_com_axial"]
        self.m_payload = r["payload"] + r["tool_allowance"]
        self.drives = {
            j: Drivetrain(j, arm["joints"][j]["drive"], arm["joints"][j]["stage"],
                          catalog["drive"][arm["joints"][j]["drive"]],
                          catalog["stage"][arm["joints"][j]["stage"]])
            for j in JOINTS
        }
        for j, d in self.drives.items():
            if not d.compatible():
                raise ValueError(f"{j}: stage {d.stage_id} does not fit drive frame {d.drive['frame']}")
        self.items = self._build_items()

    # ------------------------------------------------------------------ #
    def with_drive(self, joint: str, drive_id: str, stage_id: str) -> "ArmModel":
        arm = copy.deepcopy(self.arm)
        arm["joints"][joint]["drive"] = drive_id
        arm["joints"][joint]["stage"] = stage_id
        return ArmModel(arm, self.cat)

    def with_reach(self, reach: float) -> "ArmModel":
        arm = copy.deepcopy(self.arm)
        arm["requirements"]["reach"] = reach
        return ArmModel(arm, self.cat)

    # ------------------------------------------------------------------ #
    def tube(self, link: str) -> dict:
        s = self.arm["structure"][link]
        mat = self.arm["materials"][s["material"]]
        ro, ri = s["od"] / 2, s["od"] / 2 - s["wall"]
        A = math.pi * (ro ** 2 - ri ** 2)
        I = math.pi / 4 * (ro ** 4 - ri ** 4)
        J = 2 * I
        return dict(A=A, I=I, J=J, c=ro, E=mat["E"], Gm=mat["G"], Sy=mat["Sy"],
                    rho=mat["rho"], od=s["od"], wall=s["wall"], shell=s["shell_mass"])

    def _build_items(self) -> list[Item]:
        a, g = self.arm, self.arm["geometry"]
        h = a["structure"]["housings"]
        D = self.drives
        tu, tf = self.tube("upper_arm"), self.tube("forearm")
        cl = a["cables"]["linear_mass"]
        L2, L3 = self.L2, self.L3
        it = [
            Item("shoulder housing", h["shoulder"], "shoulder", 0.0),
            Item("J2 drivetrain", D["J2"].mass, "shoulder", 0.0, note=D["J2"].drive_id),
            Item("upper-arm tube", tu["rho"] * tu["A"] * L2, "upper", L2 / 2, L2),
            Item("upper-arm shells", tu["shell"], "upper", L2 / 2, L2),
            Item("elbow housing", h["elbow"], "upper", L2),
            Item("J3 drivetrain", D["J3"].mass, "upper", L2 + g["j3_drive_offset"], note=D["J3"].drive_id),
            Item("J4 drivetrain", D["J4"].mass, "forearm_rear", L2 + g["j4_drive_pos"], note=D["J4"].drive_id),
            Item("forearm tube", tf["rho"] * tf["A"] * L3, "forearm", L2 + L3 / 2, L3),
            Item("forearm shells", tf["shell"], "forearm", L2 + L3 / 2, L3),
            Item("wrist housing", h["wrist"], "wrist", self.x5),
            Item("J5 drivetrain", D["J5"].mass, "wrist", self.x5 + g["j5_drive_pos"], note=D["J5"].drive_id),
            Item("J6 cradle", h["wrist2"], "wrist2", self.x5 + 0.5 * self.d6),
            Item("J6 drivetrain", D["J6"].mass, "wrist2", self.x5 + g["j6_drive_pos"], note=D["J6"].drive_id),
            Item("tool flange", h["flange"], "tool", self.xf),
            Item("payload + tool", self.m_payload, "tool", self.xp),
            Item("harness (upper)", cl * L2, "upper", L2 / 2, L2),
            Item("harness (forearm)", cl * (self.xf - L2), "forearm", (L2 + self.xf) / 2, self.xf - L2),
        ]
        return it

    def distal(self, joint: str) -> list[Item]:
        return [i for i in self.items if i.link in DISTAL[joint]]

    # ------------------------------------------------------------- statics #
    def gravity_torque(self, joint: str) -> float:
        """Worst-case static gravity torque at the joint output [Nm]."""
        g, r = self.g, self.arm["requirements"]
        if joint == "J2":
            return g * sum(i.m * i.x for i in self.distal("J2"))
        if joint == "J3":
            return g * sum(i.m * (i.x - self.x3) for i in self.distal("J3"))
        if joint in ("J4", "J5"):
            t = g * sum(i.m * (i.x - self.x5) for i in self.distal("J5"))
            if joint == "J4":
                t += g * self.m_payload * r["payload_com_radial"]
            return t
        if joint == "J6":
            return g * self.m_payload * r["payload_com_radial"]
        if joint == "J1":
            a1 = self.arm["geometry"]["shoulder_offset"]
            m = sum(i.m * (i.x + a1) for i in self.distal("J1"))
            return g * math.sin(r["base_tilt_deg"] * DEG) * m
        raise KeyError(joint)

    # ------------------------------------------------------------ inertia #
    def load_inertia(self, joint: str) -> float:
        """Load inertia about the joint axis in its worst pose [kg m^2]."""
        def rod(i: Item) -> float:
            return i.m * i.length ** 2 / 12.0

        r = self.arm["requirements"]
        if joint in ("J1", "J2", "J3"):
            x0 = {"J1": -self.arm["geometry"]["shoulder_offset"], "J2": 0.0, "J3": self.x3}[joint]
            Jl = sum(i.m * (i.x - x0) ** 2 + rod(i) for i in self.distal(joint))
            if joint == "J1":   # shoulder package spinning about J1: ~ m*(0.06 m)^2/2
                Jl += 0.5 * (self.arm["structure"]["housings"]["shoulder"] + self.drives["J2"].mass) * 0.06 ** 2
            return Jl
        if joint in ("J4", "J5"):
            Jl = sum(i.m * (i.x - self.x5) ** 2 for i in self.distal("J5"))
            if joint == "J4":   # wrist housing + J5 drive spin about J4 axis
                Jl += 0.5 * (self.arm["structure"]["housings"]["wrist"] + self.drives["J5"].mass) * 0.03 ** 2
                Jl += self.m_payload * r["payload_com_radial"] ** 2
            return Jl
        if joint == "J6":
            return self.m_payload * (r["payload_com_radial"] ** 2 + r["tool_gyration_radius"] ** 2)
        raise KeyError(joint)

    # ------------------------------------------------------- requirements #
    def joint_requirements(self, joint: str) -> dict:
        a = self.arm
        mo, sf = a["motion"], a["safety"]
        d = self.drives[joint]
        tg = self.gravity_torque(joint)
        Jl = self.load_inertia(joint)
        Jr = d.reflected_inertia
        alpha = mo["accel_dps2"][joint] * DEG
        ta = (Jl + Jr) * alpha
        tf = mo["friction"][joint]
        req_cont = sf["sf_continuous"] * (tg + tf)
        req_peak = sf["sf_peak"] * (tg + ta + tf)
        req_speed = mo["speed_dps"][joint]
        res = dict(
            joint=joint, gravity=tg, inertia_load=Jl, inertia_reflected=Jr,
            accel=ta, friction=tf, req_cont=req_cont, req_peak=req_peak,
            req_speed=req_speed, avail_cont=d.cont_torque, avail_peak=d.peak_torque,
            avail_speed=d.speed_dps, stiffness=d.stiffness, backlash_arcmin=d.backlash_rad / DEG * 60,
            brake_hold=d.brake_hold, ratio=d.ratio_total, mass=d.mass, price=d.price,
        )
        res["margin_cont"] = d.cont_torque / req_cont if req_cont > 0 else math.inf
        res["margin_peak"] = d.peak_torque / req_peak if req_peak > 0 else math.inf
        res["margin_speed"] = d.speed_dps / req_speed
        res["inertia_ratio"] = Jl / Jr if Jr > 0 else math.inf
        checks = {
            "continuous": res["margin_cont"] >= 1.0,
            "peak": res["margin_peak"] >= 1.0,
            "speed": res["margin_speed"] >= 1.0,
        }
        if joint == "J2":
            need = sf["sf_brake"] * tg
            res["brake_req"] = need
            checks["brake"] = d.brake_hold >= need
        res["checks"] = checks
        res["ok"] = all(checks.values())
        return res

    # ----------------------------------------------------------- structure #
    def tube_check(self, link: str) -> dict:
        """Root bending stress and end deflection/slope of a link tube."""
        a = self.arm
        t = self.tube(link)
        clamp = a["geometry"]["tube_clamp_length"]
        if link == "upper_arm":
            x0, x1, joint = 0.0, self.L2, "J2"
            beyond = [i for i in self.items if i.link in DISTAL["J3"] or i.name in ("elbow housing", "J3 drivetrain")]
        else:
            x0, x1, joint = self.x3, self.x5, "J3"
            beyond = [i for i in self.items if i.link in DISTAL["J5"] or i.name in ("wrist housing", "J5 drivetrain")]
        Lf = (x1 - x0) - 2 * clamp                     # free (unclamped) tube length
        xr, xe = x0 + clamp, x1 - clamp                 # root / end of free length
        g = self.g
        w = g * (t["rho"] * t["A"] + t["shell"] / (x1 - x0) + a["cables"]["linear_mass"])  # N/m
        V = g * sum(i.m for i in beyond)
        Me = g * sum(i.m * (i.x - xe) for i in beyond)
        M_root = Me + V * Lf + w * Lf ** 2 / 2
        dyn = a["safety"]["structural_dyn_factor"]
        sigma = dyn * M_root * t["c"] / t["I"]
        EI = t["E"] * t["I"]
        delta = V * Lf ** 3 / (3 * EI) + Me * Lf ** 2 / (2 * EI) + w * Lf ** 4 / (8 * EI)
        theta = V * Lf ** 2 / (2 * EI) + Me * Lf / EI + w * Lf ** 3 / (6 * EI)
        # flange deflection contribution: end deflection + slope * lever to flange
        flange = delta + theta * (self.xf - xe)
        return dict(link=link, od=t["od"], wall=t["wall"], free_length=Lf, M_root=M_root,
                    sigma=sigma, sf_yield=t["Sy"] / sigma, delta_end=delta, theta_end=theta,
                    flange_contrib=flange, I=t["I"])

    def deflection_budget(self) -> dict:
        """Static flange deflection in worst pose with rated payload, plus
        backlash lost motion. Returns contributions in metres."""
        D = self.drives
        lever = {
            "J1": self.arm["geometry"]["shoulder_offset"] + self.xf,
            "J2": self.xf, "J3": self.xf - self.x3, "J4": self.d6, "J5": self.d6, "J6": 0.0,
        }
        compliance = {}
        for j in ("J2", "J3", "J5"):
            compliance[j] = self.gravity_torque(j) / D[j].stiffness * lever[j]
        tubes = {k: self.tube_check(k)["flange_contrib"] for k in ("upper_arm", "forearm")}
        lost = {j: D[j].backlash_rad * lever[j] for j in JOINTS}
        static_total = sum(compliance.values()) + sum(tubes.values())
        return dict(compliance=compliance, tubes=tubes, static_total=static_total,
                    lost_motion=lost, lost_total=sum(lost.values()), lever=lever)

    # ----------------------------------------------------- bearings/shafts #
    def bearing_check(self, joint: str) -> dict:
        a = self.arm
        jc = a["joints"][joint]
        b = self.cat["bearing"][jc["bearing"]]
        dyn = a["safety"]["structural_dyn_factor"]
        g = self.g
        W = g * sum(i.m for i in self.distal(joint))       # weight carried
        if joint == "J1":
            M = self.moment_about_J1()
            Fa = W
            if b["kind"] == "crossed_roller":
                # equivalent radial load for a single crossed-roller: P = X Fr + Y Fa,
                # moment converted with dp ~ (d+D)/2: Fr_eq = 2M/dp (catalog method, X=1, Y=0.45)
                dp = (b["d"] + b["D"]) / 2
                P = dyn * (2 * M / dp + 0.45 * Fa)
                moment_ok = dyn * M <= b.get("moment_rating", 0)
            else:
                s = jc["bearing_spacing"]
                P = dyn * max(M / s, 0.56 * M / s + 1.8 * Fa)
                moment_ok = True
        elif joint == "J4" and b["kind"] != "crossed_roller":
            # J4 axis runs along the forearm: the distal links hang off the
            # bearing pair as a cantilever. Front bearing (nearer the wrist) at
            # j4_bearing_pos from J3, rear bearing `spacing` behind it.
            # R_front = W + M/s, M = sum m g (x_i - x_front) about the front bearing.
            s = jc["bearing_spacing"]
            xb = self.x3 + a["geometry"]["j4_bearing_pos"]
            M = g * sum(i.m * (i.x - xb) for i in self.distal(joint))
            P = dyn * (W + M / s)
            moment_ok = True
        else:
            # Joint load shared by a bearing pair; moment about the axis is the
            # joint torque (carried by the drive), so bearings see weight +
            # inertial forces. Off-centre component: assume 25 % imbalance.
            Fr = W * 0.75
            P = dyn * Fr
            moment_ok = True
        n = a["motion"]["mean_speed_rpm"]
        L10h = 1e6 / (60 * n) * (b["C"] / P) ** (10 / 3 if b["kind"] == "crossed_roller" else 3)
        s0 = b["C0"] / P
        # printed seat: bearing outer race pressed into a printed bore (projected area)
        mats = a["materials"]
        p_seat = P / (b["D"] * b["B"])
        return dict(joint=joint, bearing=b["name"], P=P, L10h=L10h, s0=s0, moment_ok=moment_ok,
                    seat_pressure=p_seat,
                    seat_ok_petg=p_seat <= mats["petg"]["sustained_bearing_pressure"],
                    seat_ok_pacf=p_seat <= mats["pa_cf"]["sustained_bearing_pressure"],
                    ok=L10h >= a["safety"]["min_bearing_L10h"] and s0 >= 2.0 and moment_ok)

    def moment_about_J1(self) -> float:
        a1 = self.arm["geometry"]["shoulder_offset"]
        return self.g * sum(i.m * (i.x + a1) for i in self.distal("J1"))

    def shaft_diameter(self, joint: str, overhang: float = 0.015) -> dict:
        """Minimum solid C45 shaft for peak torque + bending (max shear theory)."""
        st = self.arm["materials"]["steel_c45"]
        sf = self.arm["safety"]["sf_yield_metal"]
        r = self.joint_requirements(joint)
        T = max(r["avail_peak"], r["req_peak"])  # shaft must survive what the drive can deliver
        F = self.g * sum(i.m for i in self.distal(joint)) * self.arm["safety"]["structural_dyn_factor"]
        M = F * overhang
        tau_allow = 0.5 * st["Sy"] / sf
        d = (16 / (math.pi * tau_allow) * math.hypot(M, T)) ** (1 / 3)
        return dict(joint=joint, T=T, M=M, d_min=d)

    # -------------------------------------------------------------- totals #
    def total_mass(self) -> float:
        base_extra = self.drives["J1"].mass
        return sum(i.m for i in self.items) + base_extra - self.m_payload

    def summary(self) -> dict:
        reqs = {j: self.joint_requirements(j) for j in JOINTS}
        tubes = {k: self.tube_check(k) for k in ("upper_arm", "forearm")}
        defl = self.deflection_budget()
        brg = {j: self.bearing_check(j) for j in JOINTS}
        sf = self.arm["safety"]
        checks = {
            "joints": all(r["ok"] for r in reqs.values()),
            "tubes": all(t["sf_yield"] >= sf["sf_yield_metal"] for t in tubes.values()),
            "deflection": defl["static_total"] * 1000 <= sf["max_flange_deflection_mm"],
            "lost_motion": defl["lost_total"] * 1000 <= sf["max_lost_motion_mm"],
            "bearings": all(b["ok"] for b in brg.values()),
        }
        return dict(reqs=reqs, tubes=tubes, defl=defl, bearings=brg, checks=checks,
                    ok=all(checks.values()))
