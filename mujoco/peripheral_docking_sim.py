"""
Baseline docking simulations (androgynous peripheral systems) in MuJoCo:

    python peripheral_docking_sim.py --system idss   [--handover ...] [--viewer] [--plot]
    python peripheral_docking_sim.py --system spadex [--handover ...] [--viewer] [--plot]

Sequence
  HOLD_ACQUIRE -> APPROACH (V-bar glide slope) -> GATE (3 m hold)
  -> FINAL (constant closing rate) -> CONTACT (thrusters off, free drift)
  -> SOFT_CAPTURE (ring latches; 6-DOF SCS attenuates loads)
  -> RETRACT (ring drawn in, alignment stiffened) -> HARD_CAPTURE (hooks)
  -> MATED (leak check / power transfer) -> UNDOCK -> DONE

First-contact conditions are checked against the system's capture envelope
so the three docking concepts (GSAT-10 probe/drogue, IDSS, SPADEX) can be
compared on equal terms (see compare_baselines.py).
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import mujoco

from docking_sim import RelNavKF, quat_from_axis_angle, quat_mul, quat2mat, read_handover
from peripheral_model import BASELINES, build_xml

G0 = 9.80665
YAW180 = np.array([0.0, 0.0, 0.0, 1.0])
IDENT = np.array([1.0, 0.0, 0.0, 0.0])

PHASES = ["HOLD_ACQUIRE", "APPROACH", "GATE", "FINAL", "CONTACT", "SOFT_CAPTURE",
          "RETRACT", "HARD_CAPTURE", "MATED", "UNDOCK", "DONE", "ABORT"]


class PeripheralDockingSim:
    def __init__(self, args):
        self.args = args
        # args.cfg (optional) lets optimisers pass a modified Baseline
        self.cfg = cfg = getattr(args, "cfg", None) or BASELINES[args.system]
        self.rng = np.random.default_rng(args.seed)

        pos = np.array(cfg.default_pos, float)
        vel = np.array(cfg.default_vel, float)
        if args.handover:
            h = read_handover(args.handover)
            pos, vel = h["pos"], h["vel"]
            print(f"[handover] GMAT state @ MJD {h['mjd']:.6f}: r = {pos.round(2)} m, v = {vel.round(4)} m/s")
        side = 1.0 if pos[1] > 0 else -1.0
        self.side = side
        # GMAT is CoM-to-CoM; shift by the target port lever arm so the
        # commanded standoff is measured from the docking port.
        pos = pos + np.array([0.0, side * cfg.tgt_port_y, 0.0])
        tgt_q = IDENT if side > 0 else YAW180
        chs_q = YAW180 if side > 0 else IDENT
        # small initial pointing errors
        chs_q = quat_mul(chs_q, quat_from_axis_angle([0.4, 0.1, 1.0], math.radians(2.0)))
        tgt_q = quat_mul(tgt_q, quat_from_axis_angle([1.0, 0.3, 0.2], math.radians(0.3)))

        self.m = mujoco.MjModel.from_xml_string(self.make_xml(cfg, pos, chs_q, tgt_q))
        self.d = mujoco.MjData(self.m)
        m, d = self.m, self.d
        nm = lambda t, n: mujoco.mj_name2id(m, t, n)
        B, S, J, E = (mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_SITE,
                      mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_EQUALITY)
        self.b_tgt, self.b_chs = nm(B, "target"), nm(B, "chaser")
        self.b_tport, self.b_ring = nm(B, "tgt_port"), nm(B, "scs_ring")
        self.b_tank = nm(B, "chs_tank")
        self.b_xfer, self.b_ttank = nm(B, "chs_xfer"), nm(B, "tgt_tank")
        self.s_tring, self.s_cring = nm(S, "tgt_ring"), nm(S, "chs_ring")
        self.j_tgt, self.j_chs = nm(J, "target_free"), nm(J, "chaser_free")
        self.j_scs = {k: nm(J, "scs_" + k) for k in ("x", "y", "z", "rx", "ry", "rz")}
        self.eq_soft, self.eq_hard = nm(E, "soft_capture"), nm(E, "hard_capture")
        self.a_drive = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "scs_drive")
        self.chs_bodies = [self.b_chs, self.b_tank, self.b_xfer, nm(B, "scs_base"), self.b_ring]
        self.tgt_bodies = [self.b_tgt, self.b_ttank, self.b_tport]
        self.ring_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] == self.b_ring}
        self.tport_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] == self.b_tport}
        self.k_nominal = {k: m.jnt_stiffness[j] for k, j in self.j_scs.items()}

        a = m.jnt_dofadr[self.j_chs]
        d.qvel[a:a + 3] = vel
        a = m.jnt_dofadr[self.j_tgt]
        d.qvel[a + 3:a + 6] = np.radians([0.002, -0.001, 0.0015])
        d.qpos[m.jnt_qposadr[self.j_scs["z"]]] = cfg.mech.ext
        mujoco.mj_forward(m, d)

        self.ring_off = np.array([0.0, cfg.chs_port_y + cfg.mech.ext, 0.0])
        self.nav = RelNavKF(np.zeros(3))
        self.nav_dt = 0.1
        self.next_nav = 0.0
        self.ctrl = np.zeros(6)
        self.tgt_ctrl = np.zeros(3)
        self.drive_cmd = cfg.mech.ext
        self.phase = "HOLD_ACQUIRE"
        self.t_phase = 0.0
        self.s_hold = None
        self.stable = 0.0
        self.retries = 0
        self.prop_used = 0.0
        self.peak_force = 0.0
        self.first_contact = None
        self.soft_time = self.hard_time = None
        self.xfer_sub, self.xfer_t, self.transferred = "LEAK_CHECK", 0.0, 0.0
        self.ext_wrench = np.zeros(6)
        self.tgt_adcs = True
        self.est = dict(s=1e9, lat=0.0, v_ax=0.0)
        self.log, self.events = [], []

    def make_xml(self, cfg, pos, chs_q, tgt_q):
        """MJCF for this run (overridden by the CAD-based mission sim)."""
        return build_xml(cfg, pos, chs_q, tgt_q)

    # ----------------------------------------------------------- utilities
    def event(self, msg):
        line = f"t={self.d.time:8.2f}s  [{self.phase:13s}] {msg}"
        self.events.append(line)
        print(line)

    def goto(self, ph, msg=""):
        self.phase, self.t_phase = ph, 0.0
        self.event(f"-> {ph} {msg}")

    def free_vel(self, j):
        a = self.m.jnt_dofadr[j]
        return self.d.qvel[a:a + 3].copy(), self.d.qvel[a + 3:a + 6].copy()

    def mass(self, bodies):
        return float(sum(self.m.body_mass[b] for b in bodies))

    def jq(self, k):
        return self.d.qpos[self.m.jnt_qposadr[self.j_scs[k]]]

    def weld_here(self, eq, b1, b2, torquescale=1.0):
        m, d = self.m, self.d
        R1 = d.xmat[b1].reshape(3, 3)
        q1inv = np.zeros(4)
        mujoco.mju_negQuat(q1inv, d.xquat[b1])
        e = m.eq_data[eq]
        e[0:3] = 0.0
        e[3:6] = R1.T @ (d.xpos[b2] - d.xpos[b1])
        e[6:10] = quat_mul(q1inv, d.xquat[b2])
        e[10] = torquescale
        d.eq_active[eq] = 1

    # ----------------------------------------------------- orbital dynamics
    def apply_cw(self):
        d, n = self.d, self.cfg.n_orbit
        d.xfrc_applied[:] = 0.0
        for root, bodies, j in ((self.b_tgt, self.tgt_bodies, self.j_tgt),
                                (self.b_chs, self.chs_bodies, self.j_chs)):
            x, y, z = d.subtree_com[root]
            v, _ = self.free_vel(j)
            acc = np.array([3 * n * n * x + 2 * n * v[1], -2 * n * v[0], -n * n * z])
            d.xfrc_applied[root, :3] = self.mass(bodies) * acc
        d.xfrc_applied[self.b_chs] += self.ext_wrench

    def roll_error_deg(self):
        """Roll of the chaser about the docking axis relative to the nominal clocking."""
        q_des = quat_mul(self.d.xquat[self.b_tgt].copy(), YAW180)
        err = np.zeros(3)
        mujoco.mju_subQuat(err, q_des, self.d.xquat[self.b_chs].copy())
        return math.degrees(err[1])            # chaser docking axis = body +y

    # ------------------------------------------------------------ geometry
    def ring_state(self):
        """Chaser ring pose in the target-port frame (truth)."""
        d = self.d
        Rt = d.site_xmat[self.s_tring].reshape(3, 3)
        Rc = d.site_xmat[self.s_cring].reshape(3, 3)
        p = Rt.T @ (d.site_xpos[self.s_cring] - d.site_xpos[self.s_tring])
        tilt = math.degrees(math.acos(float(np.clip(-(Rc[:, 2] @ Rt[:, 2]), -1, 1))))
        return p, tilt

    def truth_rel(self):
        d = self.d
        Rc = d.xmat[self.b_chs].reshape(3, 3)
        p_nom = d.xpos[self.b_chs] + Rc @ self.ring_off
        axis = d.site_xmat[self.s_tring].reshape(3, 3)[:, 2].copy()
        return p_nom - d.site_xpos[self.s_tring], axis

    # ------------------------------------------------------------------ GNC
    def gnc(self):
        cfg, d = self.cfg, self.d
        rel, _ = self.truth_rel()
        rng = np.linalg.norm(rel)
        sigma = cfg.sensor_sigma0 + cfg.sensor_k * rng
        z = rel + self.rng.normal(0, sigma, 3)
        q_t = quat_mul(d.xquat[self.b_tgt].copy(),
                       quat_from_axis_angle(self.rng.normal(size=3) + 1e-9,
                                            math.radians(0.1) * abs(self.rng.normal())))
        _, w_t = self.free_vel(self.j_tgt)
        R_c = d.xmat[self.b_chs].reshape(3, 3)
        m_c = self.mass(self.chs_bodies)
        self.nav.step(z, sigma, self.nav_dt, R_c @ self.ctrl[:3] / m_c)
        r, v = self.nav.pos, self.nav.vel
        R_t = quat2mat(q_t)
        axis = R_t @ np.array([0.0, 1.0, 0.0])
        s = float(r @ axis)
        lat = r - s * axis
        v_ax = float(v @ axis)
        v_lat = v - v_ax * axis
        self.est = dict(s=s, lat=float(np.linalg.norm(lat)), v_ax=v_ax)

        # ---- target attitude hold (ISS CMGs / SDX02 wheels) ----
        if self.tgt_adcs:
            q_ref = IDENT if self.side > 0 else YAW180
            err = np.zeros(3)
            mujoco.mju_subQuat(err, q_ref, d.xquat[self.b_tgt].copy())
            wn = 0.05
            T = cfg.tgt_I * (wn * wn * err - 2 * 0.9 * wn * w_t)
            self.tgt_ctrl = np.clip(T, -cfg.tgt_tmax, cfg.tgt_tmax)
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
        else:  # UNDOCK
            v_des = cfg.v_max / 2 if s < cfg.standoff else 0.0
        wn = 0.08 if s > 5 else 0.15
        acc = -(wn ** 2) * lat - 2 * 0.9 * wn * v_lat + 0.2 * (v_des - v_ax) * axis
        F = R_c.T @ (m_c * acc)
        F[np.abs(F) < cfg.deadband] = 0.0
        F = np.clip(F, -cfg.fmax, cfg.fmax)

        q_des = quat_mul(q_t, YAW180)
        err = np.zeros(3)
        mujoco.mju_subQuat(err, q_des, d.xquat[self.b_chs].copy())
        _, w_c = self.free_vel(self.j_chs)
        w_des = R_c.T @ (R_t @ w_t)
        wa = 0.35
        T = cfg.chs_I * (wa * wa * err - 2 * 0.9 * wa * (w_c - w_des))
        self.ctrl[:3] = F
        self.ctrl[3:] = np.clip(T, -cfg.tmax, cfg.tmax)

    # ------------------------------------------------------- state machine
    def contact_force(self):
        m, d = self.m, self.d
        f6 = np.zeros(6)
        tot = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if (c.geom1 in self.ring_geoms and c.geom2 in self.tport_geoms) or \
               (c.geom2 in self.ring_geoms and c.geom1 in self.tport_geoms):
                mujoco.mj_contactForce(m, d, i, f6)
                tot += abs(f6[0])
        return tot

    def record_first_contact(self):
        d = self.d
        p, tilt = self.ring_state()
        Rt = d.site_xmat[self.s_tring].reshape(3, 3)
        v_c, w_c = self.free_vel(self.j_chs)
        v_t, w_t = self.free_vel(self.j_tgt)
        R_c = d.xmat[self.b_chs].reshape(3, 3)
        R_tb = d.xmat[self.b_tgt].reshape(3, 3)
        w_t_world = R_tb @ w_t
        r_ct = d.site_xpos[self.s_cring] - d.xpos[self.b_tgt]
        dv = Rt.T @ (v_c - (v_t + np.cross(w_t_world, r_ct)))
        dw = R_c @ w_c - w_t_world
        self.first_contact = dict(
            t=d.time, v_close=-dv[2], lat=math.hypot(p[0], p[1]), ang=tilt,
            lat_rate=math.hypot(dv[0], dv[1]), ang_rate=math.degrees(np.linalg.norm(dw)))
        fc = self.first_contact
        self.event("first contact: v_close={:.1f} mm/s  lat={:.1f} mm  ang={:.2f} deg  "
                   "lat_rate={:.1f} mm/s  ang_rate={:.3f} deg/s".format(
                       fc["v_close"] * 1e3, fc["lat"] * 1e3, fc["ang"], fc["lat_rate"] * 1e3, fc["ang_rate"]))

    def check_capture(self):
        cfg = self.cfg
        p, tilt = self.ring_state()
        radial = math.hypot(p[0], p[1])
        if p[2] < 2 * cfg.mech.ring_r + cfg.latch_gap and radial < cfg.latch_lat and tilt < cfg.latch_tilt:
            self.weld_here(self.eq_soft, self.b_ring, self.b_tport, cfg.soft_torquescale)
            if cfg.mech.slit:
                # pins now key the rings in roll: lock the SCS roll axis at once
                self.m.jnt_stiffness[self.j_scs["rz"]] = 15.0 * self.k_nominal["rz"]
            self.soft_time = self.d.time
            self.tgt_adcs = False
            self.goto("SOFT_CAPTURE", f"(latches closed: lateral {radial*1e3:.1f} mm, tilt {tilt:.2f} deg)")

    def update_phase(self, dt):
        cfg, d = self.cfg, self.d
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
            v_c, w_c = self.free_vel(self.j_chs)
            v_t, w_t = self.free_vel(self.j_tgt)
            R_c = d.xmat[self.b_chs].reshape(3, 3)
            R_t = d.xmat[self.b_tgt].reshape(3, 3)
            wt = R_t @ w_t
            dv = np.linalg.norm(v_c - (v_t + np.cross(wt, d.xpos[self.b_chs] - d.xpos[self.b_tgt])))
            dw = np.linalg.norm(R_c @ w_c - wt)
            ok = dv < 0.1 * cfg.v_final and dw < math.radians(0.05)
            self.stable = self.stable + dt if ok else 0.0
            if self.stable > 3.0:
                for k in ("x", "y", "rx", "ry", "rz"):
                    self.m.jnt_stiffness[self.j_scs[k]] = 15.0 * self.k_nominal[k]
                self.goto("RETRACT", f"(loads attenuated, dv={dv*1e3:.2f} mm/s; retracting ring)")
        elif ph == "RETRACT":
            self.drive_cmd = max(0.0, self.drive_cmd - cfg.retract_rate * dt)
            lat_ok = all(abs(self.jq(k)) < 0.004 for k in ("x", "y"))
            ang_ok = all(abs(math.degrees(self.jq(k))) < 0.3 for k in ("rx", "ry", "rz"))
            roll_ok = cfg.hook_roll_tol <= 0 or abs(self.roll_error_deg()) < cfg.hook_roll_tol
            if self.drive_cmd == 0.0 and self.jq("z") < 0.004 and lat_ok and ang_ok and roll_ok:
                self.weld_here(self.eq_hard, self.b_chs, self.b_tgt)
                self.hard_time = d.time
                self.goto("HARD_CAPTURE", "(structural hooks closed, interface sealed)")
        elif ph == "HARD_CAPTURE" and self.t_phase > 5:
            self.goto("MATED", f"({cfg.mated_label})")
        elif ph == "MATED" and cfg.xfer_mass > 0 and self.xfer_sub != "DONE":
            self.transfer_step(dt)
        elif ph == "MATED" and self.t_phase > cfg.mated_time:
            d.eq_active[self.eq_hard] = 0
            d.eq_active[self.eq_soft] = 0
            for k in ("x", "y", "rx", "ry", "rz"):
                self.m.jnt_stiffness[self.j_scs[k]] = self.k_nominal[k]
            self.drive_cmd = cfg.mech.ext
            self.tgt_adcs = True
            self.nav = RelNavKF(np.zeros(3))
            self.goto("UNDOCK", "(hooks + latches released, ring push-off)")
        elif ph == "UNDOCK" and s > cfg.standoff - 0.5 and abs(self.est["v_ax"]) < 0.02:
            self.goto("DONE", f"(chaser at {cfg.standoff:.0f} m)")

    def set_mass(self, body, mass, r):
        mass = max(mass, 0.01)
        self.m.body_mass[body] = mass
        self.m.body_inertia[body] = 0.4 * mass * r * r

    def transfer_step(self, dt):
        """Central coupling: engage -> leak check -> transfer -> purge."""
        cfg = self.cfg
        self.xfer_t += dt
        if self.xfer_sub == "LEAK_CHECK" and self.xfer_t > 5.0:
            self.xfer_sub, self.xfer_t = "TRANSFER", 0.0
            self.event("coupling engaged, pressure-decay leak check passed; valves OPEN")
        elif self.xfer_sub == "TRANSFER":
            dm = min(cfg.xfer_rate * dt, cfg.xfer_mass - self.transferred,
                     self.m.body_mass[self.b_xfer] - 0.01)
            if dm > 0:
                self.set_mass(self.b_xfer, self.m.body_mass[self.b_xfer] - dm, 0.12)
                self.set_mass(self.b_ttank, self.m.body_mass[self.b_ttank] + dm, 0.15)
                self.transferred += dm
            if dm <= 1e-9:
                self.xfer_sub, self.xfer_t = "PURGE", 0.0
                self.event(f"transfer complete: {self.transferred:.2f} kg; valves CLOSED, coupling purge")
        elif self.xfer_sub == "PURGE" and self.xfer_t > 5.0:
            self.xfer_sub = "DONE"
            self.t_phase = cfg.mated_time + 1.0      # proceed to undock
            self.event("coupling retracted")

    # ------------------------------------------------------------------ run
    def step(self):
        m, d, cfg = self.m, self.d, self.cfg
        if d.time >= self.next_nav - 1e-9:
            self.gnc()
            self.update_phase(self.nav_dt)
            self.next_nav += self.nav_dt
        d.ctrl[:6] = self.ctrl
        d.ctrl[self.a_drive] = self.drive_cmd
        d.ctrl[7:10] = self.tgt_ctrl
        dm = np.sum(np.abs(self.ctrl[:3])) / (cfg.isp * G0) * m.opt.timestep
        if dm > 0:
            self.prop_used += dm
            m.body_mass[self.b_tank] = max(m.body_mass[self.b_tank] - dm, 0.01)
        self.apply_cw()
        mujoco.mj_step(m, d)
        fc = self.contact_force()
        self.peak_force = max(self.peak_force, fc)
        if fc > 0 and self.first_contact is None:
            self.record_first_contact()
        if self.phase in ("CONTACT", "FINAL") and fc > 0:
            self.check_capture()
        return fc

    def record(self, fc):
        d = self.d
        rel, axis = self.truth_rel()
        s = float(rel @ axis)
        lat = float(np.linalg.norm(rel - s * axis))
        v_c, _ = self.free_vel(self.j_chs)
        v_t, _ = self.free_vel(self.j_tgt)
        self.log.append([d.time, PHASES.index(self.phase), s, lat, self.est["s"], self.est["lat"],
                         float(np.linalg.norm(v_c - v_t)), *d.xpos[self.b_chs], self.jq("z"),
                         int(d.eq_active[self.eq_soft]), int(d.eq_active[self.eq_hard]), fc,
                         float(np.linalg.norm(self.ctrl[:3])), self.m.body_mass[self.b_tank],
                         self.m.body_mass[self.b_xfer], self.m.body_mass[self.b_ttank]])

    def run(self):
        a = self.args
        every = max(1, int(round(0.1 / self.m.opt.timestep)))
        viewer = None
        if a.viewer:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(self.m, self.d)
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = self.b_chs
            viewer.cam.distance = 25.0 if self.cfg.key == "idss" else 5.0
            viewer.cam.azimuth, viewer.cam.elevation = 135, -20
        t0w, t0s, k = time.time(), self.d.time, 0
        fc_max = 0.0
        while self.d.time < a.max_time:
            if self.phase == "DONE" and self.t_phase > 5:
                break
            if self.phase == "ABORT" and self.retries > 2:
                break
            fc_max = max(fc_max, self.step())   # peak force within each log interval
            if k % every == 0:
                self.record(fc_max)
                fc_max = 0.0
            k += 1
            if viewer is not None:
                if not viewer.is_running():
                    break
                if k % 20 == 0:
                    viewer.sync()
                    lag = (self.d.time - t0s) / a.speed - (time.time() - t0w)
                    if lag > 0:
                        time.sleep(lag)
        if viewer is not None:
            viewer.close()
        return self.summary()

    def summary(self):
        cfg = self.cfg
        ok = self.hard_time is not None and (cfg.xfer_mass <= 0 or self.transferred >= cfg.xfer_mass - 1e-6)
        print(f"\n================ {cfg.title} ================")
        print(f" final phase           : {self.phase}")
        print(f" sim time              : {self.d.time:.1f} s")
        print(f" soft / hard capture   : {self.soft_time and round(self.soft_time,1)} s / {self.hard_time and round(self.hard_time,1)} s")
        print(f" capture retries       : {self.retries}")
        print(f" peak ring contact     : {self.peak_force:.1f} N")
        print(f" chaser RCS propellant : {self.prop_used:.3f} kg")
        if cfg.xfer_mass > 0:
            print(f" propellant transferred: {self.transferred:.2f} kg "
                  f"(client tank {self.m.body_mass[self.b_ttank]:.2f} kg)")
        fc, env = self.first_contact, cfg.envelope
        self.in_envelope = None
        if fc:
            checks = {
                "closing velocity": (env["v_close"][0] <= fc["v_close"] <= env["v_close"][1],
                                     f'{fc["v_close"]*1e3:.1f} mm/s in [{env["v_close"][0]*1e3:.0f}, {env["v_close"][1]*1e3:.0f}]'),
                "lateral misalign": (fc["lat"] <= env["lat"], f'{fc["lat"]*1e3:.1f} <= {env["lat"]*1e3:.0f} mm'),
                "angular misalign": (fc["ang"] <= env["ang"], f'{fc["ang"]:.2f} <= {env["ang"]} deg'),
                "lateral rate": (fc["lat_rate"] <= env["lat_rate"], f'{fc["lat_rate"]*1e3:.1f} <= {env["lat_rate"]*1e3:.0f} mm/s'),
                "angular rate": (fc["ang_rate"] <= env["ang_rate"], f'{fc["ang_rate"]:.3f} <= {env["ang_rate"]} deg/s'),
            }
            print(" capture envelope at first contact:")
            for name, (good, txt) in checks.items():
                print(f"   {'OK  ' if good else 'FAIL'} {name:17s} {txt}")
            self.in_envelope = all(g for g, _ in checks.values())
        print(f" result                : {'SUCCESS' if ok else 'FAILED'}")
        return ok

    def save(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        hdr = ["t", "phase", "s_true", "lat_true", "s_est", "lat_est", "rel_speed",
               "svc_x", "svc_y", "svc_z", "stroke", "latched", "hard", "contact_N",
               "thrust_N", "svc_prop_kg", "svc_xfer_kg", "client_tank_kg"]
        p = os.path.join(outdir, "docking_log.csv")
        with open(p, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(hdr)
            w.writerows(self.log)
        with open(os.path.join(outdir, "docking_events.txt"), "w") as f:
            f.write("\n".join(self.events) + "\n")
        print(f" log                   : {p}")

    def plot(self, outdir):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        L = np.array(self.log)
        t = L[:, 0]
        fig, ax = plt.subplots(2, 2, figsize=(12, 8))
        ax[0, 0].semilogy(t, np.maximum(L[:, 2], 1e-3), label="true")
        ax[0, 0].semilogy(t, np.maximum(L[:, 4], 1e-3), "--", label="estimate")
        ax[0, 0].set_ylabel("ring-to-ring axial range [m]"); ax[0, 0].legend()
        ax[0, 1].plot(t, L[:, 3] * 1e3); ax[0, 1].set_ylabel("lateral misalignment [mm]")
        ax[1, 0].plot(t, L[:, 13], label="ring contact [N]")
        ax[1, 0].plot(t, L[:, 10] * 1e3, label="SCS extension [mm]"); ax[1, 0].legend()
        ax[1, 0].set_xlabel("t [s]")
        ax[1, 1].step(t, L[:, 1]); ax[1, 1].set_yticks(range(len(PHASES)))
        ax[1, 1].set_yticklabels(PHASES, fontsize=7); ax[1, 1].set_xlabel("t [s]")
        for a_ in ax.flat:
            a_.grid(alpha=0.3)
        fig.suptitle(self.cfg.title)
        fig.tight_layout()
        p = os.path.join(outdir, "docking_plots.png")
        fig.savefig(p, dpi=110)
        print(f" plots                 : {p}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--system", choices=sorted(BASELINES), required=True)
    ap.add_argument("--handover", help="GMAT hand-over file (IDSS_Handover.txt / SPADEX_Handover.txt)")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--max-time", type=float, default=4000.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    out = args.out or os.path.join("output", args.system)
    sim = PeripheralDockingSim(args)
    ok = sim.run()
    sim.save(out)
    if args.plot:
        sim.plot(out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
