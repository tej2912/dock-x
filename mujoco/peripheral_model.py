"""
MJCF builder for the two BASELINE docking systems (androgynous, peripheral):

  * IDSS   - International Docking System Standard (NASA IDSS IDD).  Baseline
             scenario: Crew-Dragon-class chaser docking to an ISS IDSS
             Docking Adapter (IDA) on Node 2 forward.
  * SPADEX - ISRO Space Docking Experiment (PSLV-C60, Dec 2024): SDX01
             (chaser) docking to SDX02 (target), two ~220 kg satellites.

Both use a peripheral androgynous interface:
    capture ring + 3 inward-leaning guide petals per side (interleaved 60 deg)
    chaser Soft-Capture System (SCS): ring on a 6-DOF compliant mount
        (axial drive + lateral/tilt/roll spring-dampers = load attenuation)
    soft capture : latches on the chaser ring grab the target ring
    retract/align: ring pulled in, alignment stiffness raised
    hard capture : structural hooks close (rigid mate)

Dimensions marked "approx." are engineering estimates for simulation, not
values from the IDSS IDD or ISRO documentation.

World frame = target LVLH (x = R-bar, y = V-bar, z = H-bar), like the GMAT
scripts.  Every vehicle is built with its docking port on body +y.
"""
from dataclasses import dataclass, field
import math
import os

import numpy as np


# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
@dataclass
class Mechanism:
    R: float                 # capture-ring radius [m]
    ring_r: float            # ring tube (capsule) radius
    n_ring: int              # capsules approximating the ring
    petal_h: float           # petal height above ring plane
    petal_beta: float        # inward lean [deg]
    petal_w: float           # petal width at base
    petal_t: float           # petal thickness
    scs_mass: float          # moving ring mass
    ext: float               # SCS extension before contact
    kp_axial: float          # axial drive stiffness (position servo) [N/m]
    c_axial: float           # axial damping [N s/m]
    k_lat: float             # lateral stiffness [N/m]
    c_lat: float
    k_tilt: float            # tilt/roll stiffness [N m/rad]
    c_tilt: float
    lat_range: float = 0.08  # lateral stroke [m]
    tilt_range: float = 6.0  # tilt stroke [deg]
    petal_span: float = 0.0  # deg; >0 -> tapered petal of constant angular span (as in the CAD)
    tgt_petal_phase: float = 90.0
    chs_petal_phase: float = 30.0   # interleaves after the 180 deg yaw flip
    # ---- SPADEX-style slit petals + guide pins (androgynous keying) ----
    slit: bool = False       # central slit in every petal, guide pin on every ring
    pin_r: float = 0.002     # guide-pin radius [m]
    slit_clear: float = 0.0005   # slit width = 2 pin_r + slit_clear
    slit_v: float = 0.016    # V-entry width at the petal tip [m]
    slit_v_frac: float = 0.4     # fraction of petal height occupied by the V entry
    pin_engage: float = 1.0      # pin tip first meets the other petal at this fraction of its height


@dataclass
class Baseline:
    key: str
    title: str
    n_orbit: float                      # mean motion of target orbit [rad/s]
    timestep: float
    # ---- target ----
    tgt_name: str
    tgt_mass: float
    tgt_inertia: str
    tgt_port_y: float                   # CoM -> ring plane along body +y
    tgt_port_mass: float
    tgt_tmax: float                     # attitude-control torque limit
    tgt_I: float                        # scalar inertia for gain scheduling
    # ---- chaser ----
    chs_name: str
    chs_dry: float
    chs_prop: float
    chs_inertia: str
    chs_port_y: float                   # CoM -> SCS base along body +y
    chs_I: float
    fmax: float
    tmax: float
    deadband: float
    isp: float
    mech: Mechanism
    # ---- guidance ----
    v_max: float
    k_v: float
    v_final: float
    gate_s: float
    drift_s: float                      # free-drift starts at this ring gap
    standoff: float                     # retreat distance after undock
    latch_gap: float
    latch_lat: float
    latch_tilt: float                   # deg
    sensor_sigma0: float
    sensor_k: float
    retract_rate: float                 # m/s
    mated_time: float
    mated_label: str
    default_pos: tuple
    default_vel: tuple
    envelope: dict = field(default_factory=dict)
    # ---- propellant transfer through the central coupling (0 = none) ----
    tgt_prop: float = 0.0               # target tank before transfer [kg]
    chs_xfer: float = 0.0               # chaser's transfer tank [kg]
    xfer_mass: float = 0.0              # propellant to transfer [kg]
    xfer_rate: float = 0.0              # time-scaled flow rate [kg/s]
    # ---- visuals ----
    cad_visual: bool = False            # use cad/out/stl meshes for the dock
    bus_half: tuple = (0.42, 0.40, 0.45)  # smallsat bus half-sizes (chaser)
    tgt_bus_half: tuple = (0.42, 0.40, 0.45)
    # ---- capture security ----
    soft_torquescale: float = 1.0       # soft-capture latch rotational hold (1 = rigid weld)
    hook_roll_tol: float = 0.0          # deg; >0 -> hooks only close if roll error is within this


# --------------------------------------------------------------------------
# Geometry helpers
# --------------------------------------------------------------------------
def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def _petal_box(R, h, beta_deg, w, t, phi_deg):
    """Box geom for one petal in port-local frame (+z = out of the port)."""
    b = math.radians(beta_deg)
    p = math.radians(phi_deg)
    radial = np.array([math.cos(p), math.sin(p), 0.0])
    tang = np.array([-math.sin(p), math.cos(p), 0.0])
    d = np.array([-math.sin(b) * radial[0], -math.sin(b) * radial[1], math.cos(b)])
    L = h / math.cos(b)
    base = R * radial
    centre = base + 0.5 * L * d
    yax = np.cross(d, tang)
    return (f'<geom class="dock_col" type="box" size="{w/2:.4f} {t/2:.4f} {L/2:.4f}" '
            f'pos="{_f(centre)}" xyaxes="{_f(tang)} {_f(yax)}" material="petal"/>')


def petal_arc_radius(m: "Mechanism"):
    """Mid-thickness radius of the petal at its root: outer surface 1 mm
    inside the ring ID, exactly as in the CAD (petal_gap = 1 mm)."""
    return m.R - m.ring_r - 0.001 - m.petal_t / 2


def petal_tip_inner_radius(m: "Mechanism"):
    """Innermost radius reached by a petal tip (sets the keep-out zone the
    OTHER half's interior must leave free)."""
    b = math.radians(m.petal_beta)
    return petal_arc_radius(m) - m.petal_h * math.tan(b) - 0.5 * m.petal_t / math.cos(b)


def slit_start(m: "Mechanism"):
    """Height above the petal root where the slit begins: the other ring's
    pin (at that ring's centre plane, 2*ring_r from this petal's root when
    mated) seats here, 1 mm above the slit bottom."""
    return 2 * m.ring_r - m.pin_r - 0.001


def slit_width(m: "Mechanism", hh):
    """Slit width at height hh above the root (0 below slit_start)."""
    if not m.slit or hh < slit_start(m):
        return 0.0
    w0 = 2 * m.pin_r + m.slit_clear
    h_v = m.petal_h * (1 - m.slit_v_frac)
    if hh <= h_v:
        return w0
    return w0 + (m.slit_v - w0) * (hh - h_v) / (m.petal_h - h_v)


def _plates(m, r_arc, phi_deg, intervals, n_sub, dz, overlap=1.02):
    """Flat chord plates covering angular intervals (rad, relative to phi)."""
    out = []
    for a0, a1 in intervals:
        if a1 - a0 <= 1e-4:
            continue
        step = (a1 - a0) / n_sub
        for j in range(n_sub):
            c = a0 + (j + 0.5) * step
            hs = step / 2
            w = 2 * r_arc * math.sin(hs) * overlap
            out.append(_petal_box(r_arc * math.cos(hs), dz, m.petal_beta, w, m.petal_t,
                                  phi_deg + math.degrees(c)))
    return out


def _petal_tapered(m: "Mechanism", r_clear, phi_deg, n_seg=4, n_ang=3):
    """Conical-sector petal (constant angular span, like the CAD)
    approximated by flat plates (chord error < 1 mm). With m.slit, each
    height segment leaves a central slit (parallel, then a V entry at the tip)."""
    half = math.radians(m.petal_span / 2)
    Rc = petal_arc_radius(m)
    tb = math.tan(math.radians(m.petal_beta))
    if m.slit:
        s0 = slit_start(m)
        n_up = 8
        edges = [0.0, s0] + [s0 + (m.petal_h - s0) * (k + 1) / n_up for k in range(n_up)]
    else:
        edges = [m.petal_h * k / n_seg for k in range(n_seg + 1)]
    out = []
    for z0, z1 in zip(edges[:-1], edges[1:]):
        dz = z1 - z0
        r_arc = Rc - z0 * tb
        # plates are recessed to the WIDEST slot width in their band (the top, since
        # the V opens upward) so no ledge ever protrudes into the slot; the true
        # sloped slot edge is supplied by the smooth rails below
        w_s = 0.0 if (not m.slit or z1 <= slit_start(m) + 1e-9) else slit_width(m, z1 - 1e-9)
        if w_s <= 0:
            plates = _plates(m, r_arc, phi_deg, [(-half, half)], n_ang, dz)
        else:
            ha = (w_s / 2) / (r_arc - dz * tb)
            plates = _plates(m, r_arc, phi_deg, [(-half, -ha), (ha, half)], 2, dz, overlap=1.0)
        out += [_shift_z(b, z0) for b in plates]
    if m.slit:
        out += _slit_rails(m, phi_deg)
    return out


def _slit_rails(m: "Mechanism", phi_deg):
    """Smooth slot edges: a capsule (radius = half the petal thickness) along each
    side of the slot, parallel section then V entry, lying in the petal mid-surface.
    Its inner surface sits exactly on the design slot edge."""
    Rc = petal_arc_radius(m)
    tb = math.tan(math.radians(m.petal_beta))
    rr = m.petal_t / 2
    s0 = slit_start(m)
    h_v = max(m.petal_h * (1 - m.slit_v_frac), s0)
    hs = [s0, h_v, m.petal_h] if h_v > s0 + 1e-6 else [s0, m.petal_h]
    out = []
    for side in (-1, 1):
        pts = []
        for hh in hs:
            w = slit_width(m, min(max(hh, s0 + 1e-9), m.petal_h))
            r_mid = Rc - hh * tb
            a = math.radians(phi_deg) + side * (w / 2 + rr) / r_mid
            pts.append((r_mid * math.cos(a), r_mid * math.sin(a), hh))
        for p0, p1 in zip(pts[:-1], pts[1:]):
            out.append(f'<geom class="dock_col" type="capsule" size="{rr:.5f}" material="petal" '
                       f'fromto="{_f(p0)} {_f(p1)}"/>')
    return out


def pin_tip_radius(m: "Mechanism"):
    """Pin reaches 1.5 mm past the other petal's inner surface at the
    engagement height (pin_engage x petal_h): the pin first touches the
    petal there, so the V entry must cover that height."""
    b = math.radians(m.petal_beta)
    h_e = m.pin_engage * m.petal_h
    return petal_arc_radius(m) - h_e * math.tan(b) - 0.5 * m.petal_t / math.cos(b) - 0.0015


def max_slit_v(m: "Mechanism", finger_min=0.004):
    """Widest V entry that still leaves two fingers >= finger_min at the tip."""
    r_tip = petal_arc_radius(m) - m.petal_h * math.tan(math.radians(m.petal_beta))
    return 2 * r_tip * math.sin(math.radians(m.petal_span / 2)) - 2 * finger_min


def guide_pins(m: "Mechanism", petal_phase):
    """One radial pin per gap between this ring's petals (where the other
    half's petals arrive), at the ring centre plane, reaching through the
    other half's petal slit."""
    if not m.slit:
        return []
    r_out = m.R - m.ring_r + 0.001                          # anchored in the ring
    r_in = pin_tip_radius(m)
    g = []
    for k in range(3):
        a = math.radians(petal_phase + 60 + 120 * k)
        c, s = math.cos(a), math.sin(a)
        g.append(f'<geom class="dock_col" type="capsule" size="{m.pin_r}" material="latch" '
                 f'fromto="{r_out*c:.5f} {r_out*s:.5f} 0 {r_in*c:.5f} {r_in*s:.5f} 0"/>')
    return g


def _shift_z(box_xml, dz):
    import re
    mm = re.search(r'pos="([^"]+)"', box_xml)
    x, y, z = (float(v) for v in mm.group(1).split())
    return box_xml.replace(mm.group(0), f'pos="{x:.6g} {y:.6g} {z + dz:.6g}"', 1)


def port_geoms(m: Mechanism, petal_phase: float, site: str, visuals: bool = True) -> str:
    g = []
    for k in range(m.n_ring):
        a0 = 2 * math.pi * k / m.n_ring
        a1 = 2 * math.pi * (k + 1) / m.n_ring
        g.append(f'<geom class="dock_col" type="capsule" size="{m.ring_r}" material="ring" '
                 f'fromto="{m.R*math.cos(a0):.5f} {m.R*math.sin(a0):.5f} 0 '
                 f'{m.R*math.cos(a1):.5f} {m.R*math.sin(a1):.5f} 0"/>')
    g.extend(guide_pins(m, petal_phase))
    # Petals sit inside the ring: a flat plate's corners must clear the
    # opposite ring's inner edge when the two rings meet.
    r_clear = m.R - m.ring_r - 0.006
    R_p = math.sqrt(r_clear ** 2 - (m.petal_w / 2) ** 2)
    for k in range(3):
        if m.petal_span > 0:
            g.extend(_petal_tapered(m, r_clear, petal_phase + 120 * k))
            continue
        g.append(_petal_box(R_p, m.petal_h, m.petal_beta, m.petal_w, m.petal_t,
                            petal_phase + 120 * k))
        if not visuals:
            continue
        # latch / striker (visual)
        a = math.radians(petal_phase + 60 + 120 * k)
        g.append(f'<geom class="visual" type="box" size="0.03 0.03 0.02" '
                 f'pos="{m.R*0.93*math.cos(a):.4f} {m.R*0.93*math.sin(a):.4f} 0.0" material="latch"/>')
    if visuals:
        g.append(f'<geom class="visual" type="cylinder" size="{m.R*0.82:.4f} {m.ring_r:.4f}" '
                 f'pos="0 0 {-1.5*m.ring_r:.4f}" material="hatch"/>')
    g.append(f'<site name="{site}" pos="0 0 0"/>')
    return "\n          ".join(g)


# --------------------------------------------------------------------------
# Vehicle visuals (port on +y)
# --------------------------------------------------------------------------
def iss_visual(port_y):
    v = [
        # Node 2 + PMA-2 + IDA-2 stack ending at the ring plane
        f'<geom class="bus_col" type="cylinder" size="2.2 2.6" pos="0 {port_y-4.6:.2f} 0" euler="90 0 0" material="white"/>',
        f'<geom class="visual" type="cylinder" size="1.0 0.7" pos="0 {port_y-1.3:.2f} 0" euler="90 0 0" material="white"/>',
        f'<geom class="visual" type="cylinder" size="0.9 0.3" pos="0 {port_y-0.3:.2f} 0" euler="90 0 0" material="metal"/>',
        # US Lab / Node 1 / FGB behind
        f'<geom class="visual" type="cylinder" size="2.2 4.2" pos="0 {port_y-11.4:.2f} 0" euler="90 0 0" material="white"/>',
        '<geom class="visual" type="cylinder" size="2.1 6.0" pos="0 -14 0" euler="90 0 0" material="white"/>',
        # integrated truss along orbit normal
        '<geom class="visual" type="box" size="1.6 1.6 50" pos="2.5 -8 0" material="metal"/>',
    ]
    for sz in (-1, 1):
        for zc in (30, 44):
            for sx in (-1, 1):
                v.append(f'<geom class="visual" type="box" size="0.05 17 6" '
                         f'pos="{2.5 + sx*0.1:.1f} {-8 + sx*18:.1f} {sz*zc}" material="solar"/>')
        v.append(f'<geom class="visual" type="box" size="7 0.05 3" pos="-6 -8 {sz*16}" material="white"/>')
    return "\n      ".join(v)


def dragon_visual(port_y):
    v = ['<geom class="bus_col" type="cylinder" size="1.85 2.0" pos="0 -3.6 0" euler="90 0 0" material="trunk"/>']
    # capsule as a stack of frustum slices
    y0, y1, r0, r1 = -1.6, port_y - 0.3, 1.85, 0.75
    n = 6
    for k in range(n):
        ya = y0 + (y1 - y0) * k / n
        yb = y0 + (y1 - y0) * (k + 1) / n
        r = r0 + (r1 - r0) * (k + 0.5) / n
        cls = "bus_col" if k < 3 else "visual"
        v.append(f'<geom class="{cls}" type="cylinder" size="{r:.3f} {(yb-ya)/2:.3f}" '
                 f'pos="0 {(ya+yb)/2:.3f} 0" euler="90 0 0" material="white"/>')
    v.append(f'<geom class="visual" type="box" size="0.7 0.05 0.5" pos="0 {port_y-0.6:.2f} 1.2" euler="30 0 0" material="white"/>')
    v.append('<geom class="visual" type="cylinder" size="1.86 0.4" pos="0 -5.2 0" euler="90 0 0" material="solar"/>')
    return "\n      ".join(v)


def sdx_visual(port_y, gold=True, half=(0.42, 0.40, 0.45)):
    """Generic smallsat bus (SPADEX SDX01/02, Dock X servicer/client)."""
    hx, hy, hz = half
    mat = "mli_gold" if gold else "mli_silver"
    v = [f'<geom class="bus_col" type="box" size="{hx} {hy} {hz}" material="{mat}"/>']
    for sz in (-1, 1):
        v.append(f'<geom class="visual" type="capsule" size="0.015" fromto="0 0 {sz*hz} 0 0 {sz*(hz+0.2):.3f}" material="metal"/>')
        v.append(f'<geom class="visual" type="box" size="0.01 {hy*0.95:.3f} {hz*1.2:.3f}" pos="0 0 {sz*(hz+0.2+hz*1.2):.3f}" material="solar"/>')
    v.append(f'<geom class="visual" type="cylinder" size="{hx*0.3:.3f} 0.04" pos="{-hx-0.04:.3f} 0 {hz*0.4:.3f}" euler="0 90 0" material="white"/>')
    v.append(f'<geom class="visual" type="box" size="0.04 0.03 0.04" pos="{hx*0.65:.3f} {hy+0.03:.3f} {hz*0.65:.3f}" material="metal"/>')
    return "\n      ".join(v)


# --------------------------------------------------------------------------
# Dock X CAD meshes (cad/out/stl, millimetres, z out of the dock)
# --------------------------------------------------------------------------
CAD_STL = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad", "out", "stl"))
CAD_RGB = {"structure": "0.80 0.80 0.84", "capture_ring": "0.95 0.55 0.10", "latches": "0.85 0.10 0.10",
           "hooks": "0.10 0.35 0.80", "pedestal": "0.55 0.55 0.60", "fuel": "0.10 0.70 0.30",
           "strikers": "0.10 0.35 0.80", "posts": "0.40 0.40 0.45", "pads": "0.90 0.75 0.20",
           "hook_drive": "0.20 0.25 0.60", "sensors": "0.55 0.20 0.70", "fiducials": "0.95 0.20 0.60"}
# CAD petals sit at 0+120k (active) and 60+120k (passive); these yaw offsets
# put them on the collision petals (30+120k / 90+120k) and reproduce the
# CAD's mated clocking after the sim's 180-deg yaw flip (offsets sum to 180).
CAD_ROT_ACTIVE, CAD_ROT_PASSIVE = 30.0, 150.0


def cad_available():
    return os.path.isfile(os.path.join(CAD_STL, "active_structure.stl"))


def cad_assets():
    names = [("a", k) for k in ("structure", "hooks", "pedestal", "capture_ring", "latches",
                                "hook_drive", "sensors")] + [("p", "fiducials")] + \
            [("a", "fuel_ext")] + \
            [("p", k) for k in ("structure", "capture_ring", "posts", "strikers", "pedestal", "pads", "fuel")]
    out = []
    for side, k in names:
        f = os.path.join(CAD_STL, ("active_" if side == "a" else "passive_") + k + ".stl")
        out.append(f'<mesh name="cad_{side}_{k}" file="{f}" scale="0.001 0.001 0.001" inertia="shell"/>')
    return "\n    ".join(out)


def cad_geoms(side, parts):
    rot = CAD_ROT_ACTIVE if side == "a" else CAD_ROT_PASSIVE
    g = []
    for k in parts:
        rgb = CAD_RGB[k.replace("_ext", "")]
        g.append(f'<geom class="visual" type="mesh" mesh="cad_{side}_{k}" euler="0 0 {rot}" rgba="{rgb} 1" mass="0"/>')
    return "\n          ".join(g)


def stewart_legs_xml(rot):
    """Sites for the 6 actuator legs (CAD layout) -> drawn as tendons."""
    base, ring = [], []
    for k in range(3):
        for s in (-1, 1):
            a_b = math.radians(120 * k + s * 12 + rot)
            a_r = math.radians(120 * k + s * (60 - 12) + rot)
            base.append((0.079 * math.cos(a_b), 0.079 * math.sin(a_b), -0.0495))
            ring.append((0.075 * math.cos(a_r), 0.075 * math.sin(a_r), -0.0125))
    return base, ring


# --------------------------------------------------------------------------
# Baseline definitions
# --------------------------------------------------------------------------
MU = 398600.4418


def _n(alt_km):
    a = 6378.137 + alt_km
    return math.sqrt(MU / a ** 3)


IDSS = Baseline(
    key="idss", title="IDSS: Crew-Dragon-class chaser -> ISS IDA (Node 2 fwd)",
    n_orbit=_n(418.0), timestep=0.002,
    tgt_name="ISS", tgt_mass=420000.0, tgt_inertia="1.4e8 1.1e8 6.0e7",
    tgt_port_y=10.0, tgt_port_mass=300.0, tgt_tmax=400.0, tgt_I=1.1e8,
    chs_name="Dragon", chs_dry=9800.0, chs_prop=2500.0, chs_inertia="18000 9000 18000",
    chs_port_y=1.95, chs_I=15000.0, fmax=400.0, tmax=2000.0, deadband=3.0, isp=300.0,
    mech=Mechanism(R=0.60, ring_r=0.025, n_ring=36, petal_h=0.26, petal_beta=25.0,
                   petal_w=0.30, petal_t=0.02, scs_mass=120.0, ext=0.18,
                   kp_axial=6000.0, c_axial=9000.0, k_lat=4000.0, c_lat=5000.0,
                   k_tilt=6000.0, c_tilt=6000.0, lat_range=0.10, tilt_range=6.0),
    v_max=0.20, k_v=0.012, v_final=0.08, gate_s=3.0, drift_s=0.30, standoff=20.0,
    latch_gap=0.015, latch_lat=0.03, latch_tilt=2.0,
    sensor_sigma0=0.003, sensor_k=0.001, retract_rate=0.01, mated_time=30.0,
    mated_label="leak check / hatch-open readiness",
    default_pos=(0.3, 20.0, -0.2), default_vel=(0.0, 0.0, 0.0),
    # IDSS IDD capture envelope (nominal values)
    envelope=dict(v_close=(0.05, 0.10), lat=0.10, ang=4.0, lat_rate=0.04, ang_rate=0.4),
)

SPADEX = Baseline(
    key="spadex", title="SPADEX: SDX01 (chaser) -> SDX02 (target), ISRO",
    n_orbit=_n(475.0), timestep=0.002,
    tgt_name="SDX02", tgt_mass=220.0, tgt_inertia="28 25 30",
    tgt_port_y=0.45, tgt_port_mass=3.0, tgt_tmax=0.1, tgt_I=28.0,
    chs_name="SDX01", chs_dry=190.0, chs_prop=25.0, chs_inertia="28 25 30",
    chs_port_y=0.45, chs_I=28.0, fmax=4.0, tmax=0.3, deadband=0.02, isp=220.0,
    mech=Mechanism(R=0.225, ring_r=0.012, n_ring=28, petal_h=0.10, petal_beta=25.0,
                   petal_w=0.16, petal_t=0.008, scs_mass=4.0, ext=0.06,
                   kp_axial=150.0, c_axial=200.0, k_lat=120.0, c_lat=150.0,
                   k_tilt=40.0, c_tilt=30.0, lat_range=0.04, tilt_range=6.0),
    v_max=0.05, k_v=0.004, v_final=0.010, gate_s=3.0, drift_s=0.08, standoff=15.0,
    latch_gap=0.008, latch_lat=0.012, latch_tilt=2.0,
    sensor_sigma0=0.002, sensor_k=0.001, retract_rate=0.002, mated_time=30.0,
    mated_label="power transfer demo",
    default_pos=(0.1, -15.0, 0.05), default_vel=(0.0, 0.0, 0.0),
    # assumed simulation envelope (approx., scaled from public SPADEX info)
    envelope=dict(v_close=(0.005, 0.015), lat=0.03, ang=2.0, lat_rate=0.005, ang_rate=0.2),
)

DOCK200 = Baseline(
    key="dock200", title="Dock X: 200 mm IDSS-derived dock, smallsat servicer -> client (with refuelling)",
    n_orbit=_n(500.0), timestep=0.001,
    tgt_name="Client", tgt_mass=120.0, tgt_inertia="6 5 6",
    tgt_port_y=0.31, tgt_port_mass=1.5, tgt_tmax=0.02, tgt_I=6.0,
    chs_name="Servicer", chs_dry=150.0, chs_prop=20.0, chs_inertia="10 9 10",
    chs_port_y=0.36, chs_I=10.0, fmax=2.0, tmax=0.05, deadband=0.01, isp=220.0,
    # matches the CAD: capture ring r 70..80 mm, 38 mm petals at 25 deg,
    # 40 mm Stewart extension
    # petal/compliance values: optimisation round 1 (optimize_dock200.py)
    mech=Mechanism(R=0.075, ring_r=0.005, n_ring=32, petal_h=0.0431, petal_beta=23.3,
                   petal_w=0.046, petal_t=0.003, scs_mass=0.5, ext=0.04,
                   kp_axial=144.5, c_axial=149.8, k_lat=36.7, c_lat=16.7,
                   k_tilt=1.42, c_tilt=0.54, lat_range=0.015, tilt_range=6.0, petal_span=44.7,
                   slit=True, pin_r=0.002, slit_clear=0.001, slit_v=0.016, slit_v_frac=0.4),
    v_max=0.03, k_v=0.003, v_final=0.010, gate_s=2.0, drift_s=0.06, standoff=5.0,
    latch_gap=0.004, latch_lat=0.010, latch_tilt=2.0,
    sensor_sigma0=0.001, sensor_k=0.0005, retract_rate=0.002, mated_time=10.0,
    mated_label="fuel coupling engaged",
    default_pos=(0.05, -10.0, 0.03), default_vel=(0.0, 0.0, 0.0),
    # design targets for this dock (not a standard)
    envelope=dict(v_close=(0.005, 0.015), lat=0.015, ang=2.0, lat_rate=0.003, ang_rate=0.2),
    tgt_prop=2.0, chs_xfer=15.0, xfer_mass=12.0, xfer_rate=0.2,
    cad_visual=True, bus_half=(0.30, 0.30, 0.30), tgt_bus_half=(0.25, 0.25, 0.25),
    soft_torquescale=0.02, hook_roll_tol=1.5,
)

# ---- shared design parameters (design/dock200_design.json, written by the optimiser) ----
_DESIGN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "design", "dock200_design.json")
if os.path.isfile(_DESIGN):
    import dataclasses as _dc
    import json as _json
    with open(_DESIGN) as _fh:
        _d = _json.load(_fh)
    _mm = lambda k: _d[k] / 1000.0
    _mech = _dc.replace(
        DOCK200.mech, petal_h=_mm("petal_h_mm"), petal_beta=_d["petal_lean_deg"], petal_span=_d["petal_span_deg"],
        slit_v=_mm("slit_v_mm"), slit_v_frac=_d["slit_v_frac"], pin_engage=_d["pin_engage"],
        pin_r=_mm("pin_dia_mm") / 2, slit_clear=_mm("slit_clear_mm"),
        k_lat=_d["scs_k_lat_N_per_m"], c_lat=_d["scs_c_lat_Ns_per_m"],
        k_tilt=_d["scs_k_tilt_Nm_per_rad"], c_tilt=_d["scs_c_tilt_Nms_per_rad"],
        kp_axial=_d["scs_kp_axial_N_per_m"], c_axial=_d["scs_c_axial_Ns_per_m"])
    DOCK200 = _dc.replace(DOCK200, mech=_mech, hook_roll_tol=_d.get("hook_roll_tol_deg", DOCK200.hook_roll_tol),
                          latch_lat=_d.get("latch_lateral_tol_mm", 10.0) / 1000.0,
                          latch_tilt=_d.get("latch_tilt_tol_deg", DOCK200.latch_tilt))

BASELINES = {"idss": IDSS, "spadex": SPADEX, "dock200": DOCK200}


# --------------------------------------------------------------------------
# MJCF
# --------------------------------------------------------------------------
def build_xml(cfg: Baseline, chs_pos, chs_quat, tgt_quat) -> str:
    m = cfg.mech
    if cfg.key == "idss":
        tgt_vis, chs_vis = iss_visual(cfg.tgt_port_y), dragon_visual(cfg.chs_port_y)
    else:
        tgt_vis = sdx_visual(cfg.tgt_port_y, True, cfg.tgt_bus_half)
        chs_vis = sdx_visual(cfg.chs_port_y, False, cfg.bus_half)
    cad = cfg.cad_visual and cad_available()
    dock_group = 3 if cad else 2          # hide collision proxies when CAD is shown
    cad_asset = cad_assets() if cad else ""
    cad_tgt = cad_geoms("p", ["structure", "capture_ring", "posts", "strikers", "pedestal", "pads", "fuel",
                              "fiducials"]) if cad else ""
    cad_base = cad_geoms("a", ["structure", "hooks", "pedestal", "fuel_ext", "hook_drive", "sensors"]) if cad else ""
    cad_ring = cad_geoms("a", ["capture_ring", "latches"]) if cad else ""
    leg_sites_b = leg_sites_r = tendons = ""
    if cad:
        lb, lr_ = stewart_legs_xml(CAD_ROT_ACTIVE)
        leg_sites_b = "".join(f'<site name="leg_b{i}" pos="{_f(q)}" size="0.0045" rgba="0.2 0.2 0.25 1" group="1"/>' for i, q in enumerate(lb))
        leg_sites_r = "".join(f'<site name="leg_r{i}" pos="{_f(q)}" size="0.0045" rgba="0.2 0.2 0.25 1" group="1"/>' for i, q in enumerate(lr_))
        pairs = [(i, i) for i in range(6)]          # same pairing as the CAD
        tendons = "<tendon>" + "".join(
            f'<spatial name="leg{i}" width="0.004" rgba="0.25 0.25 0.3 1"><site site="leg_b{b}"/><site site="leg_r{r}"/></spatial>'
            for i, (b, r) in enumerate(pairs)) + "</tendon>"
    lr, tr = m.lat_range, m.tilt_range
    I_ring = m.scs_mass * m.R ** 2
    zfar = 400 if cfg.key == "idss" else 120

    return f"""<mujoco model="baseline_{cfg.key}">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{cfg.timestep}" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="5"/>
  <size memory="{"64M" if cfg.key == "idss" else "24M"}"/>
  <visual>
    <global offwidth="1600" offheight="900" fovy="40"/>
    <map znear="0.002" zfar="{zfar}"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.25 0.25 0.25" diffuse="0.7 0.7 0.7" specular="0.2 0.2 0.2"/>
  </visual>
  <asset>
    <texture name="space" type="skybox" builtin="gradient" rgb1="0 0 0.03" rgb2="0 0 0" width="512" height="512" mark="random" markrgb="1 1 1" random="0.002"/>
    <material name="white" rgba="0.92 0.92 0.92 1"/>
    <material name="trunk" rgba="0.85 0.85 0.85 1"/>
    <material name="metal" rgba="0.62 0.62 0.68 1" specular="0.9"/>
    <material name="solar" rgba="0.08 0.12 0.42 1" specular="0.7"/>
    <material name="mli_gold" rgba="0.85 0.65 0.18 1" specular="0.8"/>
    <material name="mli_silver" rgba="0.75 0.75 0.78 1" specular="0.8"/>
    <material name="ring" rgba="0.75 0.75 0.80 1" specular="0.9"/>
    <material name="petal" rgba="0.95 0.55 0.10 1" specular="0.6"/>
    <material name="latch" rgba="0.9 0.1 0.1 1"/>
    <material name="hatch" rgba="0.35 0.35 0.38 1"/>
    {cad_asset}
  </asset>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.2 0.005 0.0001"
          solref="0.01 1" solimp="0.95 0.99 0.001" margin="0.001"/>
    <default class="visual"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="bus_col"><geom contype="1" conaffinity="1" group="2"/></default>
    <default class="dock_col"><geom contype="2" conaffinity="2" group="{dock_group}" {'gap="0.001"' if m.slit else ''}/></default>
    <site size="0.02" rgba="1 0 0 1" group="4"/>
  </default>

  <worldbody>
    <light name="sun" directional="true" pos="0 0 50" dir="0.3 0.5 -1" diffuse="0.9 0.9 0.85" castshadow="true"/>

    <!-- ================= TARGET ({cfg.tgt_name}) ================= -->
    <body name="target" pos="0 0 0" quat="{_f(tgt_quat)}">
      <freejoint name="target_free"/>
      <inertial pos="0 0 0" mass="{cfg.tgt_mass}" diaginertia="{cfg.tgt_inertia}"/>
      {tgt_vis}
      <site name="tgt_cm" pos="0 0 0"/>
      <body name="tgt_tank" pos="0 0 0">
        <inertial pos="0 0 0" mass="{max(cfg.tgt_prop, 0.01)}" diaginertia="{_f([0.4*max(cfg.tgt_prop, 0.01)*0.15**2]*3)}"/>
      </body>
      <body name="tgt_port" pos="0 {cfg.tgt_port_y} 0" euler="-90 0 0">
        <inertial pos="0 0 0" mass="{cfg.tgt_port_mass}" diaginertia="{_f([cfg.tgt_port_mass*m.R**2]*3)}"/>
        {port_geoms(m, m.tgt_petal_phase, "tgt_ring", visuals=not cad)}
        {cad_tgt}
      </body>
    </body>

    <!-- ================= CHASER ({cfg.chs_name}) ================= -->
    <body name="chaser" pos="{_f(chs_pos)}" quat="{_f(chs_quat)}">
      <freejoint name="chaser_free"/>
      <inertial pos="0 0 0" mass="{cfg.chs_dry}" diaginertia="{cfg.chs_inertia}"/>
      {chs_vis}
      <site name="chs_cm" pos="0 0 0"/>
      <camera name="docking_cam" pos="{m.R*1.3:.3f} {cfg.chs_port_y:.3f} 0" xyaxes="-1 0 0 0 0 1" fovy="45"/>
      <body name="chs_tank" pos="0 0 0">
        <inertial pos="0 0 0" mass="{cfg.chs_prop}" diaginertia="{_f([0.4*cfg.chs_prop*0.3**2]*3)}"/>
      </body>
      <body name="chs_xfer" pos="0 {-0.05 if cfg.key == 'dock200' else 0} 0">
        <inertial pos="0 0 0" mass="{max(cfg.chs_xfer, 0.01)}" diaginertia="{_f([0.4*max(cfg.chs_xfer, 0.01)*0.12**2]*3)}"/>
      </body>
      <body name="scs_base" pos="0 {cfg.chs_port_y} 0" euler="-90 0 0">
        {'' if cad else f'<geom class="visual" type="cylinder" size="{m.R*1.05:.4f} {m.ring_r*1.5:.4f}" pos="0 0 {-m.ring_r*1.5:.4f}" material="metal"/>'}
        {cad_base}
        {leg_sites_b}
        <!-- Soft-Capture System: ring on a 6-DOF compliant mount -->
        <body name="scs_ring" pos="0 0 0">
          <joint name="scs_x"  type="slide" axis="1 0 0" range="-{lr} {lr}" stiffness="{m.k_lat}" damping="{m.c_lat}"/>
          <joint name="scs_y"  type="slide" axis="0 1 0" range="-{lr} {lr}" stiffness="{m.k_lat}" damping="{m.c_lat}"/>
          <joint name="scs_z"  type="slide" axis="0 0 1" range="-0.01 {m.ext + 0.03:.3f}" damping="{m.c_axial}"/>
          <joint name="scs_rx" type="hinge" axis="1 0 0" range="-{tr} {tr}" stiffness="{m.k_tilt}" damping="{m.c_tilt}"/>
          <joint name="scs_ry" type="hinge" axis="0 1 0" range="-{tr} {tr}" stiffness="{m.k_tilt}" damping="{m.c_tilt}"/>
          <joint name="scs_rz" type="hinge" axis="0 0 1" range="-{tr} {tr}" stiffness="{m.k_tilt}" damping="{m.c_tilt}"/>
          <inertial pos="0 0 0" mass="{m.scs_mass}" diaginertia="{I_ring/2:.4g} {I_ring/2:.4g} {I_ring:.4g}"/>
          {port_geoms(m, m.chs_petal_phase, "chs_ring", visuals=not cad)}
          {cad_ring}
          {leg_sites_r}
        </body>
      </body>
    </body>
  </worldbody>

  {tendons}

  <equality>
    <weld name="soft_capture" body1="scs_ring" body2="tgt_port" active="false" solref="0.03 1"/>
    <weld name="hard_capture" body1="chaser" body2="target" active="false" solref="0.03 1"/>
  </equality>

  <actuator>
    <general name="Fx" site="chs_cm" gear="1 0 0 0 0 0" ctrlrange="-{cfg.fmax} {cfg.fmax}"/>
    <general name="Fy" site="chs_cm" gear="0 1 0 0 0 0" ctrlrange="-{cfg.fmax} {cfg.fmax}"/>
    <general name="Fz" site="chs_cm" gear="0 0 1 0 0 0" ctrlrange="-{cfg.fmax} {cfg.fmax}"/>
    <general name="Tx" site="chs_cm" gear="0 0 0 1 0 0" ctrlrange="-{cfg.tmax} {cfg.tmax}"/>
    <general name="Ty" site="chs_cm" gear="0 0 0 0 1 0" ctrlrange="-{cfg.tmax} {cfg.tmax}"/>
    <general name="Tz" site="chs_cm" gear="0 0 0 0 0 1" ctrlrange="-{cfg.tmax} {cfg.tmax}"/>
    <position name="scs_drive" joint="scs_z" kp="{m.kp_axial}" ctrlrange="-0.01 {m.ext + 0.03:.3f}"/>
    <general name="tgt_Tx" site="tgt_cm" gear="0 0 0 1 0 0" ctrlrange="-{cfg.tgt_tmax} {cfg.tgt_tmax}"/>
    <general name="tgt_Ty" site="tgt_cm" gear="0 0 0 0 1 0" ctrlrange="-{cfg.tgt_tmax} {cfg.tgt_tmax}"/>
    <general name="tgt_Tz" site="tgt_cm" gear="0 0 0 0 0 1" ctrlrange="-{cfg.tgt_tmax} {cfg.tgt_tmax}"/>
  </actuator>
</mujoco>
"""


if __name__ == "__main__":
    import os, sys
    import mujoco
    here = os.path.dirname(os.path.abspath(__file__))
    for key, cfg in BASELINES.items():
        s = 1 if cfg.default_pos[1] > 0 else -1
        yaw = (0.0, 0.0, 0.0, 1.0)
        ident = (1.0, 0.0, 0.0, 0.0)
        xml = build_xml(cfg, cfg.default_pos, yaw if s > 0 else ident, ident if s > 0 else yaw)
        path = os.path.join(here, f"baseline_{key}.xml")
        with open(path, "w") as f:
            f.write(xml)
        mm = mujoco.MjModel.from_xml_string(xml)
        print(f"wrote {path}: {mm.nbody} bodies, {mm.ngeom} geoms, {mm.nu} actuators")
