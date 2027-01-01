"""
Engine-independent docking mission logic shared by the Genesis and Newton scripts.

It is a port of mujoco/peripheral_docking_sim.py + mujoco/dock200_mission_sim.py
(GNC, rel-nav Kalman filter, Clohessy-Wiltshire forces, capture state machine,
hook drive, fuel probe, propellant transfer) that talks to the physics engine only
through a small Backend interface, so all three engines fly the identical mission.

The models are the MuJoCo MJCF files (exported by export_models.py):
    dock200 : mission model built from the CAD (mujoco/dock200_cad_model.py)
    idss / spadex : baseline models (mujoco/peripheral_model.py)

Backend interface (world frame = target LVLH: x R-bar, y V-bar, z H-bar; quats w,x,y,z)
    time                         -> float
    pose(body)                   -> (pos[3], quat[4])
    vel(body)                    -> (lin[3], ang[3])   both in WORLD frame
    mass(body)                   -> float
    set_mass(body, m)            -> None (may be a no-op; returns False if unsupported)
    joint(name)                  -> (q, qd)
    set_joint_force(name, f)     -> generalized force for this step
    add_wrench(body, f, t)       -> world force/torque at the body CoM for this step
    weld(name, on)               -> activate ("soft_capture"/"hard_capture") at the CURRENT relative pose
    contact_force()              -> total normal force between capture-ring and target-port geoms [N]
    step()                       -> advance one physics step (cfg.timestep)
  or, for engines that integrate their own springs/drives (Newton):
    native_joints = True; set_compliance(k_dict); set_targets(dict); advance(dt, fine) -> peak contact [N]
"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "mujoco"))

G0 = 9.80665
YAW180 = np.array([0.0, 0.0, 0.0, 1.0])
IDENT = np.array([1.0, 0.0, 0.0, 0.0])
PHASES = ["HOLD_ACQUIRE", "APPROACH", "GATE", "FINAL", "CONTACT", "SOFT_CAPTURE",
          "RETRACT", "HARD_CAPTURE", "MATED", "UNDOCK", "DONE", "ABORT"]
SCS = ("x", "y", "z", "rx", "ry", "rz")
HANDOVER = {"dock200": "DOCK200_Handover.txt", "idss": "IDSS_Handover.txt", "spadex": "SPADEX_Handover.txt"}


# ------------------------------------------------------------------ quaternions
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qaxis(axis, ang):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    return np.concatenate([[math.cos(ang / 2)], math.sin(ang / 2) * axis])


def qmat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def qsub(qa, qb):
    """Rotation vector r (in qb's frame) with qa = qb * exp(r)  (same as mju_subQuat)."""
    d = qmul(qconj(qb), qa)
    if d[0] < 0:
        d = -d
    s = np.linalg.norm(d[1:])
    if s < 1e-12:
        return np.zeros(3)
    return 2.0 * math.atan2(s, d[0]) * d[1:] / s


# ------------------------------------------------------------------ rel-nav filter
class RelNavKF:
    """Constant-velocity Kalman filter per axis, state [p, v] (as mujoco/docking_sim.py)."""

    def __init__(self, p0, q_acc=2e-4):
        self.x = np.zeros((3, 2))
        self.x[:, 0] = p0
        self.P = np.tile(np.diag([1.0, 0.05 ** 2]), (3, 1, 1))
        self.q = q_acc
        self.initialised = False

    def step(self, z, sigma, dt, u=None):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        B = np.array([0.5 * dt * dt, dt])
        u = np.zeros(3) if u is None else u
        Q = self.q ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        H = np.array([1.0, 0.0])
        if not self.initialised:
            self.x[:, 0] = z
            self.initialised = True
            return
        for i in range(3):
            x = F @ self.x[i] + B * u[i]
            P = F @ self.P[i] @ F.T + Q
            K = P @ H / (H @ P @ H + sigma ** 2)
            self.x[i] = x + K * (z[i] - H @ x)
            self.P[i] = (np.eye(2) - np.outer(K, H)) @ P

    @property
    def pos(self):
        return self.x[:, 0].copy()

    @property
    def vel(self):
        return self.x[:, 1].copy()


def read_handover(path):
    rows = []
    for line in open(path):
        try:
            rows.append([float(t) for t in line.split()])
        except ValueError:
            continue
    r = rows[-1]
    out = {"mjd": r[0], "pos": np.array(r[1:4]) * 1000.0, "vel": np.array(r[4:7]) * 1000.0}
    if len(r) >= 11:
        out.update(svc_mass=r[7], cli_mass=r[8], svc_xfer=r[9], cli_tank=r[10])
    return out


# ------------------------------------------------------------------ scenario
def scenario(system, handover="auto", seed=1):
    """Config, initial poses and the MJCF text - identical to the MuJoCo sims."""
    import dataclasses
    from peripheral_model import BASELINES, build_xml
    cfg = BASELINES[system]
    if handover == "auto":
        p = os.path.join(ROOT, "gmat", "output", HANDOVER[system])
        handover = p if os.path.isfile(p) else None
    pos, vel = np.array(cfg.default_pos, float), np.array(cfg.default_vel, float)
    if handover:
        h = read_handover(handover)
        pos, vel = h["pos"], h["vel"]
        if system == "dock200" and "svc_mass" in h:
            cfg = dataclasses.replace(cfg, chs_prop=h["svc_mass"] - cfg.chs_dry - h["svc_xfer"],
                                      chs_xfer=h["svc_xfer"], tgt_prop=h["cli_tank"],
                                      tgt_mass=h["cli_mass"] - h["cli_tank"],
                                      xfer_mass=min(cfg.xfer_mass, h["svc_xfer"]))
        print(f"[handover] GMAT {os.path.basename(handover)}: r = {pos.round(2)} m, v = {vel.round(4)} m/s")
    else:
        print("[handover] none - built-in start state")
    side = 1.0 if pos[1] > 0 else -1.0
    pos = pos + np.array([0.0, side * cfg.tgt_port_y, 0.0])
    tgt_q = IDENT if side > 0 else YAW180
    chs_q = YAW180 if side > 0 else IDENT
    chs_q = qmul(chs_q, qaxis([0.4, 0.1, 1.0], math.radians(2.0)))
    tgt_q = qmul(tgt_q, qaxis([1.0, 0.3, 0.2], math.radians(0.3)))
    if system == "dock200":
        from dock200_cad_model import build_cad_xml
        xml = build_cad_xml(cfg, pos, chs_q, tgt_q)
    else:
        xml = build_xml(cfg, pos, chs_q, tgt_q)
    return dict(cfg=cfg, side=side, chs_pos=pos, chs_q=chs_q, tgt_q=tgt_q, vel=vel, xml=xml,
                stow_ring=(system == "dock200"), probe_at=(0.30 if system == "dock200" else 0.0),
                handover=handover, system=system, seed=seed)


# ------------------------------------------------------------------ controller
class Mission:
    def __init__(self, be, sc, engine):
        self.be, self.sc, self.engine = be, sc, engine
        self.cfg = cfg = sc["cfg"]
        self.side = sc["side"]
        self.rng = np.random.default_rng(sc["seed"])
        self.cad = sc["system"] == "dock200"
        m = cfg.mech
        self.k = {"x": m.k_lat, "y": m.k_lat, "z": 0.0, "rx": m.k_tilt, "ry": m.k_tilt, "rz": m.k_tilt}
        self.c = {"x": m.c_lat, "y": m.c_lat, "z": m.c_axial, "rx": m.c_tilt, "ry": m.c_tilt, "rz": m.c_tilt}
        self.k_nom = dict(self.k)
        self.ring_off = np.array([0.0, cfg.chs_port_y + m.ext, 0.0])
        self.chs_bodies = ["chaser", "chs_tank", "chs_xfer", "scs_base", "scs_ring"] + \
            (["hook_ring", "fuel_probe"] if self.cad else [])
        self.tgt_bodies = ["target", "tgt_tank", "tgt_port"]
        self.nav, self.nav_dt, self.next_nav = RelNavKF(np.zeros(3)), 0.1, 0.0
        self.ctrl, self.tgt_ctrl = np.zeros(6), np.zeros(3)
        self.drive_cmd, self.hook_cmd, self.probe_cmd = m.ext, 0.0, 0.0
        self.phase, self.t_phase = "HOLD_ACQUIRE", 0.0
        self.s_hold, self.stable, self.retries = None, 0.0, 0
        self.prop_used = self.peak = self.transferred = 0.0
        self.first_contact = self.soft_time = self.hard_time = None
        self.xfer_sub = "PROBE_IN" if self.cad else "LEAK_CHECK"
        self.xfer_t = 0.0
        self.tgt_adcs = True
        self.est = dict(s=1e9, lat=0.0, v_ax=0.0)
        self.log, self.events = [], []
        self.masses = {b: be.mass(b) for b in self.chs_bodies + self.tgt_bodies}
        self.mass_dirty = False
        self.leg_min, self.leg_max = 1e9, 0.0
        self.probe_mm = None
        # capture ring stowed during the approach, extended at the 2 m hold; fuel probe out at 0.30 m
        self.stow_ring, self.probe_at = sc.get("stow_ring", False), sc.get("probe_at", 0.0)
        self.ring_state = "STOWED" if self.stow_ring else "EXTENDED"
        if self.stow_ring:
            self.drive_cmd = 0.0
        self.probe_ready = False

    # --------------------------------------------------------- helpers
    def event(self, msg):
        line = f"t={self.be.time:8.2f}s  [{self.phase:13s}] {msg}"
        self.events.append(line)
        print(line, flush=True)

    def goto(self, ph, msg=""):
        self.phase, self.t_phase = ph, 0.0
        self.event(f"-> {ph} {msg}")
        if ph == "HARD_CAPTURE" and self.cad:
            self.hook_cmd = math.radians(-8.0)
            self.event("hook gang-drive: turning -8 deg to close 6 hooks")

    def R(self, body):
        return qmat(self.be.pose(body)[1])

    def w_body(self, body):
        return self.R(body).T @ self.be.vel(body)[1]

    def jq(self, k):
        return self.be.joint("scs_" + k)[0]

    def m_chs(self):
        return sum(self.masses[b] for b in self.chs_bodies)

    def m_tgt(self):
        return sum(self.masses[b] for b in self.tgt_bodies)

    def ring_state(self):
        pt, qt = self.be.pose("tgt_port")
        pc, qc = self.be.pose("scs_ring")
        Rt, Rc = qmat(qt), qmat(qc)
        p = Rt.T @ (pc - pt)
        tilt = math.degrees(math.acos(float(np.clip(-(Rc[:, 2] @ Rt[:, 2]), -1, 1))))
        return p, tilt

    def truth_rel(self):
        pc, qc = self.be.pose("chaser")
        pt, qt = self.be.pose("tgt_port")
        return pc + qmat(qc) @ self.ring_off - pt, qmat(qt)[:, 2]

    def roll_error_deg(self):
        q_des = qmul(self.be.pose("target")[1], YAW180)
        return math.degrees(qsub(q_des, self.be.pose("chaser")[1])[1])

    # --------------------------------------------------------- GNC (as peripheral_docking_sim.gnc)
    def gnc(self):
        cfg = self.cfg
        rel, _ = self.truth_rel()
        sigma = cfg.sensor_sigma0 + cfg.sensor_k * np.linalg.norm(rel)
        z = rel + self.rng.normal(0, sigma, 3)
        q_true = self.be.pose("target")[1]
        q_t = qmul(q_true, qaxis(self.rng.normal(size=3) + 1e-9, math.radians(0.1) * abs(self.rng.normal())))
        w_t = self.w_body("target")
        R_c = self.R("chaser")
        m_c = self.m_chs()
        self.nav.step(z, sigma, self.nav_dt, R_c @ self.ctrl[:3] / m_c)
        r, v = self.nav.pos, self.nav.vel
        R_t = qmat(q_t)
        axis = R_t @ np.array([0.0, 1.0, 0.0])
        s = float(r @ axis)
        lat = r - s * axis
        v_ax = float(v @ axis)
        v_lat = v - v_ax * axis
        self.est = dict(s=s, lat=float(np.linalg.norm(lat)), v_ax=v_ax)
        if self.tgt_adcs:
            err = qsub(IDENT if self.side > 0 else YAW180, q_true)
            wn = 0.05
            self.tgt_ctrl = np.clip(cfg.tgt_I * (wn * wn * err - 2 * 0.9 * wn * w_t), -cfg.tgt_tmax, cfg.tgt_tmax)
        else:
            self.tgt_ctrl[:] = 0.0
        ph = self.phase
        if ph not in ("HOLD_ACQUIRE", "APPROACH", "GATE", "FINAL", "UNDOCK", "DONE", "ABORT"):
            self.ctrl[:] = 0.0
            return
        if self.s_hold is None:
            self.s_hold = s
        if ph in ("HOLD_ACQUIRE", "GATE", "ABORT", "DONE"):
            tgt = {"GATE": cfg.gate_s, "ABORT": cfg.gate_s, "DONE": cfg.standoff}.get(ph, self.s_hold)
            v_des = float(np.clip(-0.03 * (s - tgt), -cfg.v_max / 2, cfg.v_max / 2))
        elif ph == "APPROACH":
            v_des = -float(np.clip(cfg.k_v * s + cfg.v_final, cfg.v_final, cfg.v_max))
        elif ph == "FINAL":
            v_des = -cfg.v_final
        else:
            v_des = cfg.v_max / 2 if s < cfg.standoff else 0.0
        wn = 0.08 if s > 5 else 0.15
        acc = -(wn ** 2) * lat - 2 * 0.9 * wn * v_lat + 0.2 * (v_des - v_ax) * axis
        F = R_c.T @ (m_c * acc)
        F[np.abs(F) < cfg.deadband] = 0.0
        F = np.clip(F, -cfg.fmax, cfg.fmax)
        err = qsub(qmul(q_t, YAW180), self.be.pose("chaser")[1])
        w_c = self.w_body("chaser")
        w_des = R_c.T @ (R_t @ w_t)
        wa = 0.35
        self.ctrl[:3] = F
        self.ctrl[3:] = np.clip(cfg.chs_I * (wa * wa * err - 2 * 0.9 * wa * (w_c - w_des)), -cfg.tmax, cfg.tmax)

    # --------------------------------------------------------- events
    def record_first_contact(self):
        p, tilt = self.ring_state()
        Rt = self.R("tgt_port")
        v_c, w_c = self.be.vel("chaser")
        v_t, w_t = self.be.vel("target")
        r_ct = self.be.pose("scs_ring")[0] - self.be.pose("target")[0]
        dv = Rt.T @ (v_c - (v_t + np.cross(w_t, r_ct)))
        self.first_contact = dict(t=self.be.time, v_close=-dv[2], lat=math.hypot(p[0], p[1]), ang=tilt,
                                  lat_rate=math.hypot(dv[0], dv[1]), ang_rate=math.degrees(np.linalg.norm(w_c - w_t)))
        fc = self.first_contact
        self.event(f"first contact: v_close={fc['v_close']*1e3:.1f} mm/s  lat={fc['lat']*1e3:.1f} mm  "
                   f"ang={fc['ang']:.2f} deg  lat_rate={fc['lat_rate']*1e3:.1f} mm/s  ang_rate={fc['ang_rate']:.3f} deg/s")

    def check_capture(self):
        cfg = self.cfg
        p, tilt = self.ring_state()
        radial = math.hypot(p[0], p[1])
        if p[2] < 2 * cfg.mech.ring_r + cfg.latch_gap and radial < cfg.latch_lat and tilt < cfg.latch_tilt:
            self.be.weld("soft_capture", True)
            if cfg.mech.slit:
                self.k["rz"] = 15.0 * self.k_nom["rz"]
            self.soft_time = self.be.time
            self.tgt_adcs = False
            self.goto("SOFT_CAPTURE", f"(latches closed: lateral {radial*1e3:.1f} mm, tilt {tilt:.2f} deg)")

    RING_RATE = 0.004

    def ring_and_probe(self, dt):
        ext = self.cfg.mech.ext
        if self.stow_ring:
            if self.ring_state == "STOWED" and self.phase == "GATE":
                self.ring_state = "EXTENDING"
                self.event(f"client within {self.est['s']:.1f} m: capture ring extending {ext*1e3:.0f} mm")
            if self.ring_state == "EXTENDING":
                self.drive_cmd = min(ext, self.drive_cmd + self.RING_RATE * dt)
                if self.jq("z") > 0.98 * ext:
                    self.ring_state = "EXTENDED"
                    self.event(f"capture ring extended ({self.jq('z')*1e3:.1f} mm)")
            if self.ring_state == "EXTENDED" and self.phase == "UNDOCK" and self.est["s"] > 0.5:
                self.ring_state = "STOWING"
                self.event("clear of the client: capture ring stowing")
            if self.ring_state == "STOWING":
                self.drive_cmd = max(0.0, self.drive_cmd - self.RING_RATE * dt)
                if self.drive_cmd == 0.0 and self.jq("z") < 0.002:
                    self.ring_state = "STOWED"
                    self.event("capture ring stowed")
            if self.phase == "GATE" and self.ring_state != "EXTENDED":
                self.t_phase = min(self.t_phase, 19.0)
        if self.cad and self.probe_at > 0 and not self.probe_ready and self.phase in ("FINAL", "CONTACT")                 and self.est["s"] < self.probe_at:
            self.probe_cmd, self.probe_ready = 0.010, True
            self.event(f"client within {self.est['s']:.2f} m: fuel probe extending 10 mm")
        if self.phase == "ABORT" and self.probe_ready:
            self.probe_cmd, self.probe_ready = 0.0, False

    def update_phase(self, dt):
        cfg = self.cfg
        self.ring_and_probe(dt)
        self.t_phase += dt
        s, lat, ph = self.est["s"], self.est["lat"], self.phase
        if ph == "HOLD_ACQUIRE" and self.t_phase > 20:
            self.goto("APPROACH", f"(rel-nav locked, range {s:.1f} m)")
        elif ph == "APPROACH" and s <= cfg.gate_s:
            self.goto("GATE", f"({cfg.gate_s:.0f} m hold point)")
        elif ph == "GATE":
            if self.t_phase > 20 and lat < 0.6 * cfg.latch_lat and abs(self.est["v_ax"]) < 0.3 * cfg.v_final:
                self.goto("FINAL", f"(GO: lateral {lat*1e3:.1f} mm)")
            elif self.t_phase > 400:
                self.goto("ABORT", "(gate alignment not achieved)")
        elif ph == "FINAL" and s <= cfg.drift_s:
            self.goto("CONTACT", "(thrusters inhibited, free drift to contact)")
        elif ph == "CONTACT":
            if self.t_phase > 4 * cfg.drift_s / cfg.v_final + 30 or s > cfg.drift_s + 0.3:
                self.retries += 1
                self.goto("ABORT", f"(no capture, attempt {self.retries})")
        elif ph == "ABORT":
            if self.retries <= 2 and self.t_phase > 60 and abs(s - cfg.gate_s) < 0.2:
                self.goto("GATE", "(re-attempt)")
        elif ph == "SOFT_CAPTURE":
            v_c, w_c = self.be.vel("chaser")
            v_t, w_t = self.be.vel("target")
            dv = np.linalg.norm(v_c - (v_t + np.cross(w_t, self.be.pose("chaser")[0] - self.be.pose("target")[0])))
            dw = np.linalg.norm(w_c - w_t)
            self.stable = self.stable + dt if (dv < 0.1 * cfg.v_final and dw < math.radians(0.05)) else 0.0
            if self.stable > 3.0:
                for k in ("x", "y", "rx", "ry", "rz"):
                    self.k[k] = 15.0 * self.k_nom[k]
                self.goto("RETRACT", f"(loads attenuated, dv={dv*1e3:.2f} mm/s; retracting ring)")
        elif ph == "RETRACT":
            self.drive_cmd = max(0.0, self.drive_cmd - cfg.retract_rate * dt)
            lat_ok = all(abs(self.jq(k)) < 0.004 for k in ("x", "y"))
            ang_ok = all(abs(math.degrees(self.jq(k))) < 0.3 for k in ("rx", "ry", "rz"))
            roll_ok = cfg.hook_roll_tol <= 0 or abs(self.roll_error_deg()) < cfg.hook_roll_tol
            if self.drive_cmd == 0.0 and self.jq("z") < 0.004 and lat_ok and ang_ok and roll_ok:
                self.be.weld("hard_capture", True)
                self.hard_time = self.be.time
                self.goto("HARD_CAPTURE", "(structural hooks closing, interface sealing)")
        elif ph == "HARD_CAPTURE":
            hooks_ok = (not self.cad) or abs(math.degrees(self.be.joint("hook_drive")[0]) + 8.0) < 0.3
            if self.t_phase > (2.0 if self.cad else 5.0) and hooks_ok:
                self.goto("MATED", f"({cfg.mated_label})")
            elif self.t_phase > 30:
                self.retries = 99
                self.goto("ABORT", "(hooks failed to close)")
        elif ph == "MATED" and cfg.xfer_mass > 0 and self.xfer_sub != "DONE":
            self.transfer_step(dt)
        elif ph == "MATED" and self.t_phase > cfg.mated_time:
            self.be.weld("hard_capture", False)
            self.be.weld("soft_capture", False)
            self.k = dict(self.k_nom)
            self.drive_cmd = cfg.mech.ext
            self.tgt_adcs = True
            self.nav = RelNavKF(np.zeros(3))
            self.goto("UNDOCK", "(hooks + latches released, ring push-off)")
        elif ph == "UNDOCK" and s > cfg.standoff - 0.5 and abs(self.est["v_ax"]) < 0.02:
            self.goto("DONE", f"(chaser at {cfg.standoff:.0f} m)")

    def set_mass(self, body, m):
        self.masses[body] = max(m, 0.01)
        self.be.set_mass(body, self.masses[body])

    def transfer_step(self, dt):
        cfg = self.cfg
        self.xfer_t += dt
        sub = self.xfer_sub
        if sub == "PROBE_IN":
            self.probe_cmd = 0.010
            q = self.be.joint("probe")[0]
            if q > 0.0098:
                self.probe_mm = q * 1e3
                self.xfer_sub, self.xfer_t = "LEAK_CHECK", 0.0
                self.event(f"fuel probe engaged ({self.probe_mm:.1f} mm stroke), dry-break coupling open")
        elif sub == "LEAK_CHECK" and self.xfer_t > 5.0:
            self.xfer_sub, self.xfer_t = "TRANSFER", 0.0
            self.event("pressure-decay leak check passed; valves OPEN")
        elif sub == "TRANSFER":
            dm = min(cfg.xfer_rate * dt, cfg.xfer_mass - self.transferred, self.masses["chs_xfer"] - 0.01)
            if dm > 0:
                self.masses["chs_xfer"] -= dm
                self.masses["tgt_tank"] += dm
                self.transferred += dm
                self.mass_dirty = True
            if dm <= 1e-9:
                self.xfer_sub, self.xfer_t = "PURGE", 0.0
                self.event(f"transfer complete: {self.transferred:.2f} kg; valves CLOSED, coupling purge")
        elif sub == "PURGE" and self.xfer_t > 5.0:
            if self.cad:
                self.xfer_sub, self.xfer_t = "PROBE_OUT", 0.0
            else:
                self.xfer_sub = "DONE"
                self.t_phase = cfg.mated_time + 1.0
            self.event("coupling purged")
        elif sub == "PROBE_OUT":
            self.probe_cmd = 0.0
            if self.be.joint("probe")[0] < 0.0005:
                self.hook_cmd = 0.0
                self.xfer_sub, self.xfer_t = "HOOKS_OPEN", 0.0
                self.event("probe retracted; hook gang-drive opening")
        elif sub == "HOOKS_OPEN" and abs(math.degrees(self.be.joint("hook_drive")[0])) < 0.3 and self.xfer_t > 1.0:
            self.xfer_sub = "DONE"
            self.t_phase = cfg.mated_time + 1.0
            self.event("hooks open")

    # --------------------------------------------------------- one physics step
    def apply_controls(self, dt=None):
        be, cfg, m = self.be, self.cfg, self.cfg.mech
        dt = cfg.timestep if dt is None else dt
        if getattr(be, "native_joints", False):
            # springs, dampers and position drives integrated by the engine itself
            be.set_compliance(self.k)
            be.set_targets(dict(scs_z=self.drive_cmd, hook_drive=self.hook_cmd, probe=self.probe_cmd))
        else:
            self._explicit_joint_forces()
        self._wrenches(dt)

    def _explicit_joint_forces(self):
        be, m = self.be, self.cfg.mech
        for k in SCS:                                   # Stewart ring = 6 compliant axes (explicit spring-dampers)
            q, qd = be.joint("scs_" + k)
            f = -self.c[k] * qd + (m.kp_axial * (self.drive_cmd - q) if k == "z" else -self.k[k] * q)
            be.set_joint_force("scs_" + k, f)
        if self.cad:
            q, qd = be.joint("hook_drive")
            be.set_joint_force("hook_drive", 0.5 * (self.hook_cmd - q) - 0.02 * qd)
            q, qd = be.joint("probe")
            be.set_joint_force("probe", 400.0 * (self.probe_cmd - q) - 5.0 * qd)

    def _wrenches(self, dt):
        be, cfg = self.be, self.cfg
        R_c = self.R("chaser")
        be.add_wrench("chaser", R_c @ self.ctrl[:3], R_c @ self.ctrl[3:])
        be.add_wrench("target", np.zeros(3), self.R("target") @ self.tgt_ctrl)
        n = cfg.n_orbit                                  # Clohessy-Wiltshire (Hill) forces on both vehicles
        for root, mass in (("target", self.m_tgt()), ("chaser", self.m_chs())):
            (x, y, z), v = be.pose(root)[0], be.vel(root)[0]
            be.add_wrench(root, mass * np.array([3 * n * n * x + 2 * n * v[1], -2 * n * v[0], -n * n * z]), np.zeros(3))
        dm = np.sum(np.abs(self.ctrl[:3])) / (cfg.isp * G0) * dt
        if dm > 0:
            self.prop_used += dm
            self.masses["chs_tank"] = max(self.masses["chs_tank"] - dm, 0.01)
            self.mass_dirty = True

    def step(self):
        be = self.be
        if be.time >= self.next_nav - 1e-9:
            self.gnc()
            self.update_phase(self.nav_dt)
            self.next_nav += self.nav_dt
            if self.mass_dirty:
                for b in ("chs_tank", "chs_xfer", "tgt_tank"):
                    be.set_mass(b, self.masses[b])
                self.mass_dirty = False
        self.apply_controls()
        be.step()
        fc = be.contact_force()
        self.peak = max(self.peak, fc)
        if fc > 0 and self.first_contact is None:
            self.record_first_contact()
        if self.phase in ("CONTACT", "FINAL") and fc > 0:
            self.check_capture()
        if self.cad:
            L = be.leg_lengths() * 1e3
            if L is not None and len(L):
                self.leg_min, self.leg_max = min(self.leg_min, L.min()), max(self.leg_max, L.max())
        return fc

    def tick(self):
        """One 0.1 s GNC tick for backends that integrate many substeps per call (Newton: CUDA graph)."""
        be = self.be
        self.gnc()
        self.update_phase(self.nav_dt)
        if self.mass_dirty:
            for b in ("chs_tank", "chs_xfer", "tgt_tank"):
                be.set_mass(b, self.masses[b])
            self.mass_dirty = False
        self.apply_controls(self.nav_dt)
        fine = self.phase in ("CONTACT", "SOFT_CAPTURE", "RETRACT", "HARD_CAPTURE", "MATED")   # + ring-port < 0.3 m (backend)
        fc = be.advance(self.nav_dt, fine)
        self.peak = max(self.peak, fc)
        if fc > 0 and self.first_contact is None:
            self.record_first_contact()
        if self.phase in ("CONTACT", "FINAL") and fc > 0:
            self.check_capture()
        if self.cad:
            L = be.leg_lengths()
            if L is not None:
                L = L * 1e3
                self.leg_min, self.leg_max = min(self.leg_min, L.min()), max(self.leg_max, L.max())
        return fc

    def record(self, fc):
        rel, axis = self.truth_rel()
        s = float(rel @ axis)
        lat = float(np.linalg.norm(rel - s * axis))
        v_c, v_t = self.be.vel("chaser")[0], self.be.vel("target")[0]
        self.log.append([self.be.time, PHASES.index(self.phase), s, lat, self.est["s"], self.est["lat"],
                         float(np.linalg.norm(v_c - v_t)), *self.be.pose("chaser")[0], self.jq("z"),
                         int(self.soft_time is not None and self.phase not in ("UNDOCK", "DONE")),
                         int(self.hard_time is not None and self.phase not in ("UNDOCK", "DONE")), fc,
                         float(np.linalg.norm(self.ctrl[:3])), self.masses["chs_tank"], self.masses["chs_xfer"],
                         self.masses["tgt_tank"]])

    def run(self, max_time=4000.0, progress=60.0):
        import time as _t
        every = max(1, int(round(0.1 / self.cfg.timestep)))
        k, fc_max, t0, next_p = 0, 0.0, _t.time(), progress
        ticked = hasattr(self.be, "advance")
        render = getattr(self.be, "render", None)
        next_render = 0.0
        while self.be.time < max_time:
            if (self.phase == "DONE" and self.t_phase > 5) or (self.phase == "ABORT" and self.retries > 2):
                break
            if render is not None and self.be.time >= next_render:
                next_render += 0.1
                if render(self) is False:                 # viewer window closed
                    print("   viewer closed - stopping")
                    break
            if ticked:
                self.record(self.tick())
                continue
            fc_max = max(fc_max, self.step())
            if k % every == 0:
                self.record(fc_max)
                fc_max = 0.0
            k += 1
            if self.be.time >= next_p:
                next_p += progress
                print(f"   [{self.engine}] sim t = {self.be.time:6.0f} s  phase {self.phase:12s}  "
                      f"range {self.est['s']:7.3f} m   wall {_t.time()-t0:6.0f} s", flush=True)
        self.wall = _t.time() - t0
        return self.summary()

    def summary(self):
        cfg = self.cfg
        ok = self.hard_time is not None and (cfg.xfer_mass <= 0 or self.transferred >= cfg.xfer_mass - 1e-6)
        print(f"\n======== [{self.engine}] {cfg.title} ========")
        print(f" final phase           : {self.phase}")
        print(f" sim time / wall time  : {self.be.time:.1f} s / {self.wall:.0f} s")
        print(f" soft / hard capture   : {self.soft_time and round(self.soft_time, 1)} s / {self.hard_time and round(self.hard_time, 1)} s")
        print(f" capture retries       : {self.retries}")
        print(f" peak ring contact     : {self.peak:.1f} N")
        print(f" chaser RCS propellant : {self.prop_used:.3f} kg")
        if cfg.xfer_mass > 0:
            print(f" propellant transferred: {self.transferred:.2f} kg (client tank {self.masses['tgt_tank']:.2f} kg)")
        if self.cad:
            print(f" Stewart leg length    : {self.leg_min:.1f} .. {self.leg_max:.1f} mm (CAD actuator 60.4 .. 90.6 mm)")
            print(f" fuel probe            : {'engaged %.1f mm' % self.probe_mm if self.probe_mm else 'NOT engaged'}")
        print(f" result                : {'SUCCESS' if ok else 'FAILED'}")
        self.ok = ok
        return ok

    def save(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        hdr = ["t", "phase", "s_true", "lat_true", "s_est", "lat_est", "rel_speed", "svc_x", "svc_y", "svc_z",
               "stroke", "latched", "hard", "contact_N", "thrust_N", "svc_prop_kg", "svc_xfer_kg", "client_tank_kg"]
        with open(os.path.join(outdir, "docking_log.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(hdr)
            w.writerows(self.log)
        with open(os.path.join(outdir, "docking_events.txt"), "w") as f:
            f.write("\n".join(self.events) + "\n")
        print(f" log                   : {outdir}")


def follow_view(be, az_deg=12.0, el_deg=-14.0):
    """Side-on camera that keeps both docking rings in view (docking axis = world y),
    zooming in as they close: returns (lookat, camera position, forward unit vector)."""
    pr, pt = be.pose("scs_ring")[0], be.pose("tgt_port")[0]
    look = 0.5 * (pr + pt)
    dist = max(0.8, 0.9 * float(np.linalg.norm(pr - pt)) + 0.6)
    az, el = math.radians(az_deg), math.radians(el_deg)
    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    return look, look - dist * fwd, fwd


def leg_sites():
    """Stewart leg joint centres (CAD layout) in the scs_base / scs_ring frames."""
    from peripheral_model import CAD_ROT_ACTIVE, stewart_legs_xml
    b, r = stewart_legs_xml(CAD_ROT_ACTIVE)
    return np.array(b), np.array(r)


def strip_for_engine(xml, keep_equality=True, keep_actuators=False):
    """Remove MuJoCo-only elements the controller replaces itself:
    joint stiffness/damping on the compliant axes (applied as explicit forces), tendons
    (leg lengths are computed from the joint centres), actuators (thrust/torques are
    applied as body wrenches) and, optionally, the equality block (runtime welds)."""
    import re
    out = re.sub(r"<tendon>.*?</tendon>", "", xml, flags=re.S)
    if not keep_actuators:
        out = re.sub(r"<actuator>.*?</actuator>", "", out, flags=re.S)
    if not keep_equality:
        out = re.sub(r"<equality>.*?</equality>", "", out, flags=re.S)
    out = re.sub(r'(<joint name="(?:scs_[a-z]+|hook_drive|probe)"[^>]*?)\s+stiffness="[^"]*"', r"\1", out)
    out = re.sub(r'(<joint name="(?:scs_[a-z]+|hook_drive|probe)"[^>]*?)\s+damping="[^"]*"', r"\1", out)
    return out
