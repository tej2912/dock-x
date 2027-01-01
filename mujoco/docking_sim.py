"""
GSAT-10 refuelling: final approach, passive probe/drogue docking and
propellant transfer in MuJoCo.

Picks up where the GMAT script stops (servicer on V-bar, ~50 m from GSAT-10):

  HOLD_ACQUIRE  -> rel-nav filter converges on the LAM nozzle (tracking)
  APPROACH      -> closed-loop V-bar glide-slope, attitude synced to client
  GATE          -> hold 3 m out, GO/NO-GO on alignment
  FINAL         -> 4 cm/s straight-in
  PASSIVE_CAPTURE  thrusters OFF; cone + compliant probe guide the tip;
                   spring latches trigger when the tip passes the throat
  LATCHED       -> probe spring/damper passively damps relative motion
  REFUEL        -> leak check, valve open, transfer, purge (mass + CoM update)
  UNDOCK        -> latch released, back off to 10 m
  DONE

Clohessy-Wiltshire (Hill) relative-orbit forces are applied to both
spacecraft, so the world frame is GSAT-10's LVLH frame at GEO.

Usage
    python docking_sim.py                       # headless, default state
    python docking_sim.py --handover ../gmat/output/GSAT10_Handover.txt
    python docking_sim.py --viewer --speed 20   # live 3-D viewer
    python docking_sim.py --plot                # write PNG plots
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import mujoco

from gsat10_model import ModelParams, build_xml

N_GEO = 7.2921159e-5          # GEO mean motion [rad/s]
G0 = 9.80665
RCS_ISP = 225.0               # hydrazine RCS [s]

PHASES = ["HOLD_ACQUIRE", "APPROACH", "GATE", "FINAL", "PASSIVE_CAPTURE",
          "LATCHED", "REFUEL", "UNDOCK", "DONE", "ABORT"]


# ----------------------------------------------------------------------------
# GMAT hand-over file
# ----------------------------------------------------------------------------
def read_handover(path):
    """Parse GSAT10_Handover.txt written by the GMAT script.
    Columns: MJD X Y Z VX VY VZ [km, km/s] SvcMass CliMass SvcXfer CliTank."""
    rows = []
    with open(path) as f:
        for line in f:
            tok = line.split()
            try:
                rows.append([float(t) for t in tok])
            except ValueError:
                continue                      # header line
    if not rows:
        raise ValueError(f"no numeric rows in {path}")
    r = rows[-1]
    out = {"mjd": r[0],
           "pos": np.array(r[1:4]) * 1000.0,
           "vel": np.array(r[4:7]) * 1000.0}
    if len(r) >= 11:
        out.update(svc_mass=r[7], cli_mass=r[8], svc_xfer=r[9], cli_tank=r[10])
    return out


# ----------------------------------------------------------------------------
# Relative-navigation filter (lidar/camera tracking of the LAM nozzle)
# ----------------------------------------------------------------------------
class RelNavKF:
    """Constant-velocity Kalman filter, 3 independent axes, state [p, v]."""

    def __init__(self, p0, q_acc=2e-4):
        self.x = np.zeros((3, 2))
        self.x[:, 0] = p0
        self.P = np.tile(np.diag([1.0, 0.05 ** 2]), (3, 1, 1))
        self.q = q_acc
        self.initialised = False

    def step(self, z, sigma, dt, u=None):
        """u = known relative acceleration (servicer IMU / commanded thrust)."""
        F = np.array([[1.0, dt], [0.0, 1.0]])
        B = np.array([0.5 * dt * dt, dt])
        u = np.zeros(3) if u is None else u
        Q = self.q ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        H = np.array([1.0, 0.0])
        R = sigma ** 2
        if not self.initialised:
            self.x[:, 0] = z
            self.initialised = True
            return
        for i in range(3):
            x = F @ self.x[i] + B * u[i]
            P = F @ self.P[i] @ F.T + Q
            S = H @ P @ H + R
            K = P @ H / S
            self.x[i] = x + K * (z[i] - H @ x)
            self.P[i] = (np.eye(2) - np.outer(K, H)) @ P

    @property
    def pos(self):
        return self.x[:, 0].copy()

    @property
    def vel(self):
        return self.x[:, 1].copy()


def quat_from_axis_angle(axis, ang):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, axis, ang)
    return q


def quat_mul(a, b):
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, a, b)
    return q


def quat2mat(q):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q)
    return R.reshape(3, 3)


# ----------------------------------------------------------------------------
# Simulation
# ----------------------------------------------------------------------------
class DockingSim:
    def __init__(self, args):
        self.args = args
        self.rng = np.random.default_rng(args.seed)

        p = ModelParams()
        svc_vel = np.array([0.0005, 0.0, -0.0003])
        if args.handover:
            h = read_handover(args.handover)
            print(f"[handover] GMAT state @ MJD {h['mjd']:.6f}: "
                  f"r = {h['pos'].round(2)} m, v = {h['vel'].round(4)} m/s")
            p.svc_pos = tuple(h["pos"])
            svc_vel = h["vel"]
            if "svc_mass" in h:
                p.svc_xfer = h["svc_xfer"]
                p.svc_prop = max(h["svc_mass"] - p.svc_dry - h["svc_xfer"], 1.0)
                p.cli_prop = h["cli_tank"]
                p.cli_dry = h["cli_mass"] - h["cli_tank"]
        # Approach from ahead (+V-bar): flip both craft 180 deg about R-bar so
        # the LAM nozzle faces the servicer.  Relative geometry is unchanged.
        if p.svc_pos[1] > 0:
            flip = (0.0, 1.0, 0.0, 0.0)
            p.cli_quat = flip
            p.svc_quat = flip
        # small initial attitude error on the servicer
        q_err = quat_from_axis_angle([0.3, 0.2, 1.0], math.radians(3.0))
        p.svc_quat = tuple(quat_mul(np.array(p.svc_quat), q_err))
        self.p = p

        self.m = mujoco.MjModel.from_xml_string(build_xml(p))
        self.d = mujoco.MjData(self.m)
        m, d = self.m, self.d

        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        sid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.b_cli, self.b_svc = bid("gsat10"), bid("servicer")
        self.b_probe, self.b_noz = bid("probe"), bid("lam_nozzle")
        self.b_cli_tank, self.b_svc_prop = bid("gsat10_tank"), bid("svc_prop_tank")
        self.b_svc_xfer = bid("svc_xfer_tank")
        self.s_exit, self.s_throat = sid("nozzle_exit"), sid("nozzle_throat")
        self.s_tip = sid("probe_tip")
        self.j_cli, self.j_svc = jid("gsat10_free"), jid("servicer_free")
        self.j_stroke = jid("probe_stroke")
        self.eq_latch = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "latch")
        self.svc_bodies = [self.b_svc, self.b_svc_prop, self.b_svc_xfer, self.b_probe]
        self.cli_bodies = [self.b_cli, self.b_cli_tank, self.b_noz]
        self.probe_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] == self.b_probe}
        self.noz_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] == self.b_noz}
        self.bus_pair = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "gsat10_bus"),
                         mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "servicer_bus")}

        # initial velocities
        va_svc = m.jnt_dofadr[self.j_svc]
        va_cli = m.jnt_dofadr[self.j_cli]
        d.qvel[va_svc:va_svc + 3] = svc_vel
        # GSAT-10 is passive (AOCS in free drift) with a small residual tumble
        d.qvel[va_cli + 3:va_cli + 6] = np.radians([0.02, -0.015, 0.03])
        mujoco.mj_forward(m, d)

        # probe tip offset in servicer frame with probe at rest
        self.tip_off = np.array([0.0, 0.8 + p.probe_len, 0.0])

        self.nav = RelNavKF(np.zeros(3))
        self.nav_dt = 0.1
        self.next_nav = 0.0
        self.phase = "HOLD_ACQUIRE"
        self.t_phase = 0.0
        self.s_hold = None
        self.retries = 0
        self.stable_time = 0.0
        self.refuel_sub = "LEAK_CHECK"
        self.refuel_t = 0.0
        self.transferred = 0.0
        self.rcs_prop_used = 0.0
        self.capture_time = None
        self.peak_contact = 0.0
        self.bus_contact = False
        self.ctrl_hold = np.zeros(6)
        self.log = []
        self.events = []

    # ------------------------------------------------------------- helpers
    def subtree_mass(self, bodies):
        return float(sum(self.m.body_mass[b] for b in bodies))

    def set_tank(self, body, mass, radius):
        mass = max(mass, 0.1)
        self.m.body_mass[body] = mass
        self.m.body_inertia[body] = 0.4 * mass * radius ** 2

    def event(self, msg):
        line = f"t={self.d.time:8.2f}s  [{self.phase:15s}] {msg}"
        self.events.append(line)
        print(line)

    def goto(self, phase, msg=""):
        self.phase = phase
        self.t_phase = 0.0
        self.event(f"-> {phase} {msg}")

    def free_vel(self, j):
        a = self.m.jnt_dofadr[j]
        return self.d.qvel[a:a + 3].copy(), self.d.qvel[a + 3:a + 6].copy()

    # --------------------------------------------------- orbital mechanics
    def apply_cw_forces(self):
        """Hill/CW relative accelerations about the GSAT-10 reference orbit."""
        d = self.d
        d.xfrc_applied[:] = 0.0
        n = N_GEO
        for root, bodies, j in ((self.b_cli, self.cli_bodies, self.j_cli),
                                (self.b_svc, self.svc_bodies, self.j_svc)):
            x, y, z = d.subtree_com[root]
            v, _ = self.free_vel(j)
            a = np.array([3 * n * n * x + 2 * n * v[1], -2 * n * v[0], -n * n * z])
            d.xfrc_applied[root, :3] = self.subtree_mass(bodies) * a

    # ------------------------------------------------------- measurements
    def truth(self):
        d = self.d
        R_s = d.xmat[self.b_svc].reshape(3, 3)
        p_tip_nom = d.xpos[self.b_svc] + R_s @ self.tip_off
        p_exit = d.site_xpos[self.s_exit].copy()
        axis = d.site_xmat[self.s_throat].reshape(3, 3)[:, 2].copy()
        return p_tip_nom - p_exit, axis

    def measure(self):
        """Simulated lidar + camera pose estimate of the LAM nozzle."""
        rel, _ = self.truth()
        rng = np.linalg.norm(rel)
        sigma = 0.003 + 0.0015 * rng
        z = rel + self.rng.normal(0, sigma, 3)
        q_true = self.d.xquat[self.b_cli].copy()
        q_noise = quat_from_axis_angle(self.rng.normal(size=3) + 1e-9,
                                       math.radians(0.15) * abs(self.rng.normal()))
        q_meas = quat_mul(q_true, q_noise)
        _, w_body = self.free_vel(self.j_cli)
        w_meas = w_body + self.rng.normal(0, math.radians(0.002), 3)
        return z, sigma, q_meas, w_meas

    # ---------------------------------------------------------- GNC
    def gnc(self):
        m, d, p = self.m, self.d, self.p
        z, sigma, q_cli, w_cli_body = self.measure()
        R_s0 = d.xmat[self.b_svc].reshape(3, 3)
        u = R_s0 @ self.ctrl_hold[:3] / self.subtree_mass(self.svc_bodies)
        self.nav.step(z, sigma, self.nav_dt, u)
        rel = self.nav.pos
        vrel = self.nav.vel
        R_c = quat2mat(q_cli)
        axis = R_c @ np.array([0.0, -1.0, 0.0])        # LAM axis, outward
        s = float(rel @ axis)
        lat = rel - s * axis
        v_ax = float(vrel @ axis)
        v_lat = vrel - v_ax * axis
        self.est = dict(s=s, lat=np.linalg.norm(lat), v_ax=v_ax)

        ph = self.phase
        thrusters_on = ph in ("HOLD_ACQUIRE", "APPROACH", "GATE", "FINAL", "UNDOCK", "DONE", "ABORT")
        if not thrusters_on:
            self.ctrl_hold[:] = 0.0
            return

        # ---------------- translational guidance ----------------
        if self.s_hold is None:
            self.s_hold = s
        if ph in ("HOLD_ACQUIRE", "GATE", "ABORT", "DONE"):
            tgt = {"GATE": 3.0, "ABORT": 3.0, "DONE": 10.0}.get(ph, self.s_hold)
            v_des = float(np.clip(-0.02 * (s - tgt), -0.05, 0.05))
        elif ph == "APPROACH":
            v_des = -float(np.clip(0.002 * s + 0.025, 0.025, 0.12))
        elif ph == "FINAL":
            v_des = -0.04
        elif ph == "UNDOCK":
            v_des = 0.05 if s < 10.0 else float(np.clip(-0.02 * (s - 10.0), -0.05, 0.05))
        wn = 0.06 if s > 5 else 0.12
        acc = -(wn ** 2) * lat - 2 * 0.9 * wn * v_lat + 0.15 * (v_des - v_ax) * axis

        m_s = self.subtree_mass(self.svc_bodies)
        R_s = d.xmat[self.b_svc].reshape(3, 3)
        F_body = R_s.T @ (m_s * acc)
        F_body[np.abs(F_body) < 0.3] = 0.0                 # minimum impulse bit
        F_body = np.clip(F_body, -p.fmax, p.fmax)

        # ---------------- attitude: sync to client ----------------
        q_s = d.xquat[self.b_svc].copy()
        err = np.zeros(3)
        mujoco.mju_subQuat(err, q_cli, q_s)               # rotation vector, servicer frame
        _, w_s = self.free_vel(self.j_svc)                 # body frame
        w_des = R_s.T @ (R_c @ w_cli_body)
        I_s = 700.0
        wn_a = 0.35
        T_body = I_s * (wn_a ** 2) * err - 2 * 0.9 * wn_a * I_s * (w_s - w_des)
        T_body = np.clip(T_body, -p.tmax, p.tmax)

        self.ctrl_hold[:3] = F_body
        self.ctrl_hold[3:] = T_body

    # -------------------------------------------------- docking mechanism
    def tip_in_throat(self):
        d = self.d
        Rt = d.site_xmat[self.s_throat].reshape(3, 3)
        return Rt.T @ (d.site_xpos[self.s_tip] - d.site_xpos[self.s_throat])

    def engage_latch(self):
        """Activate the weld with the CURRENT relative pose (no jump)."""
        m, d = self.m, self.d
        b1, b2 = self.b_probe, self.b_noz
        R1 = d.xmat[b1].reshape(3, 3)
        relpos = R1.T @ (d.xpos[b2] - d.xpos[b1])
        q1inv = np.zeros(4)
        mujoco.mju_negQuat(q1inv, d.xquat[b1])
        relquat = quat_mul(q1inv, d.xquat[b2])
        eq = m.eq_data[self.eq_latch]
        eq[0:3] = 0.0            # anchor on body2
        eq[3:6] = relpos         # anchor on body1
        eq[6:10] = relquat
        eq[10] = 1.0             # torque scale
        d.eq_active[self.eq_latch] = 1

    def contact_force_probe_nozzle(self):
        m, d = self.m, self.d
        f6 = np.zeros(6)
        total = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            g = {c.geom1, c.geom2}
            if g == self.bus_pair:
                self.bus_contact = True
            if (c.geom1 in self.probe_geoms and c.geom2 in self.noz_geoms) or \
               (c.geom2 in self.probe_geoms and c.geom1 in self.noz_geoms):
                mujoco.mj_contactForce(m, d, i, f6)
                total += abs(f6[0])
        return total

    # ------------------------------------------------------- state machine
    def update_phase(self, dt):
        d = self.d
        self.t_phase += dt
        s = self.est["s"]
        lat = self.est["lat"]
        ph = self.phase

        if ph == "HOLD_ACQUIRE" and self.t_phase > 30.0:
            self.goto("APPROACH", f"(rel-nav locked, range {s:.1f} m)")
        elif ph == "APPROACH" and s <= 3.0:
            self.goto("GATE", "(3 m hold point)")
        elif ph == "GATE":
            _, w_s = self.free_vel(self.j_svc)
            ok = lat < 0.02 and abs(self.est["v_ax"]) < 0.005 and self.t_phase > 20.0
            if ok:
                self.goto("FINAL", f"(GO: lateral err {lat*100:.1f} cm)")
            elif self.t_phase > 300:
                self.goto("ABORT", "(gate alignment not achieved)")
        elif ph == "FINAL" and s <= 0.25:
            self.goto("PASSIVE_CAPTURE", "(thrusters inhibited, free drift into drogue)")
        elif ph == "PASSIVE_CAPTURE":
            tip = self.tip_in_throat()
            radial = math.hypot(tip[0], tip[1])
            if tip[2] < -0.05 and radial < 0.04:
                self.engage_latch()
                self.capture_time = d.time
                self.goto("LATCHED", f"(spring latches engaged, tip {(-tip[2])*100:.1f} cm past throat)")
            elif self.t_phase > 90.0 or s > 0.8:
                self.retries += 1
                if self.retries > 2:
                    self.goto("ABORT", "(capture failed 3x)")
                else:
                    self.goto("ABORT", f"(no capture, retry {self.retries})")
        elif ph == "ABORT":
            if self.retries <= 2 and self.t_phase > 60.0 and abs(s - 3.0) < 0.2:
                self.goto("GATE", "(re-attempt)")
        elif ph == "LATCHED":
            v_s, w_s = self.free_vel(self.j_svc)
            v_c, w_c = self.free_vel(self.j_cli)
            R_s = d.xmat[self.b_svc].reshape(3, 3)
            R_c = d.xmat[self.b_cli].reshape(3, 3)
            # servicer velocity relative to the co-located point of the
            # (rotating) client -> zero once the stack moves as one body
            w_c_world = R_c @ w_c
            r_sc = d.xpos[self.b_svc] - d.xpos[self.b_cli]
            dv = np.linalg.norm(v_s - (v_c + np.cross(w_c_world, r_sc)))
            dw = np.linalg.norm(R_s @ w_s - w_c_world)
            self.stable_time = self.stable_time + dt if (dv < 0.002 and dw < math.radians(0.05)) else 0.0
            if self.stable_time > 5.0:
                self.goto("REFUEL", f"(stack rigid: dv={dv*1000:.2f} mm/s)")
        elif ph == "REFUEL":
            self.refuel_step(dt)
        elif ph == "UNDOCK" and s > 9.5 and abs(self.est["v_ax"]) < 0.01:
            self.goto("DONE", "(servicer at 10 m hold, mission complete)")

    def refuel_step(self, dt):
        a = self.args
        self.refuel_t += dt
        sub = self.refuel_sub
        if sub == "LEAK_CHECK" and self.refuel_t > 10.0:
            self.refuel_sub, self.refuel_t = "TRANSFER", 0.0
            self.event("leak check passed; fill/drain valves OPEN")
        elif sub == "TRANSFER":
            xfer_avail = self.m.body_mass[self.b_svc_xfer] - 0.1
            dm = min(a.xfer_rate * dt, a.xfer_mass - self.transferred, xfer_avail)
            if dm > 0:
                self.set_tank(self.b_svc_xfer, self.m.body_mass[self.b_svc_xfer] - dm, 0.40)
                self.set_tank(self.b_cli_tank, self.m.body_mass[self.b_cli_tank] + dm, 0.50)
                self.transferred += dm
            if dm <= 1e-9 or self.transferred >= a.xfer_mass - 1e-6:
                self.refuel_sub, self.refuel_t = "PURGE", 0.0
                self.event(f"transfer complete: {self.transferred:.1f} kg; valves CLOSED, line purge")
        elif sub == "PURGE" and self.refuel_t > 10.0:
            self.d.eq_active[self.eq_latch] = 0
            self.nav = RelNavKF(np.zeros(3))
            self.goto("UNDOCK", "(latches released)")

    # ------------------------------------------------------------- run
    def step(self):
        m, d = self.m, self.d
        if d.time >= self.next_nav - 1e-9:
            self.gnc()
            self.next_nav += self.nav_dt
            self.update_phase(self.nav_dt)
        d.ctrl[:] = self.ctrl_hold
        # RCS propellant consumption
        mdot = np.sum(np.abs(self.ctrl_hold[:3])) / (RCS_ISP * G0)
        if mdot > 0:
            dm = mdot * m.opt.timestep
            self.rcs_prop_used += dm
            self.set_tank(self.b_svc_prop, m.body_mass[self.b_svc_prop] - dm, 0.45)
        self.apply_cw_forces()
        mujoco.mj_step(m, d)
        fc = self.contact_force_probe_nozzle()
        self.peak_contact = max(self.peak_contact, fc)
        return fc

    def record(self, fc):
        d = self.d
        rel, axis = self.truth()
        s_true = float(rel @ axis)
        lat_true = float(np.linalg.norm(rel - s_true * axis))
        v_s, _ = self.free_vel(self.j_svc)
        v_c, _ = self.free_vel(self.j_cli)
        stroke = d.qpos[self.m.jnt_qposadr[self.j_stroke]]
        self.log.append([d.time, PHASES.index(self.phase), s_true, lat_true,
                         self.est["s"], self.est["lat"], float(np.linalg.norm(v_s - v_c)),
                         *d.xpos[self.b_svc], stroke, int(d.eq_active[self.eq_latch]), fc,
                         float(np.linalg.norm(self.ctrl_hold[:3])),
                         self.m.body_mass[self.b_cli_tank], self.m.body_mass[self.b_svc_xfer],
                         self.m.body_mass[self.b_svc_prop]])

    def run(self):
        a = self.args
        rec_every = max(1, int(round(0.1 / self.m.opt.timestep)))
        k = 0
        viewer = None
        if a.viewer:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(self.m, self.d)
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = self.b_svc
            viewer.cam.distance = 12.0
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -20
        t_wall0 = time.time()
        t_sim0 = self.d.time
        fc_max = 0.0
        while self.d.time < a.max_time:
            if self.phase == "DONE" and self.t_phase > 10.0:
                break
            fc_max = max(fc_max, self.step())   # peak force within each log interval
            if k % rec_every == 0:
                self.record(fc_max)
                fc_max = 0.0
            k += 1
            if viewer is not None:
                if not viewer.is_running():
                    break
                if k % 20 == 0:
                    viewer.sync()
                    lag = (self.d.time - t_sim0) / a.speed - (time.time() - t_wall0)
                    if lag > 0:
                        time.sleep(lag)
        if viewer is not None:
            viewer.close()
        return self.summary()

    def summary(self):
        ok = self.capture_time is not None and self.transferred > 0
        print("\n================ GSAT-10 refuelling: MuJoCo summary ================")
        print(f" final phase            : {self.phase}")
        print(f" sim time               : {self.d.time:.1f} s")
        print(f" capture time           : {self.capture_time if self.capture_time else 'n/a'}")
        print(f" capture retries        : {self.retries}")
        print(f" peak probe/drogue force: {self.peak_contact:.1f} N")
        print(f" bus-to-bus contact     : {'YES (!)' if self.bus_contact else 'no'}")
        print(f" propellant transferred : {self.transferred:.1f} kg")
        print(f" GSAT-10 tank now       : {self.m.body_mass[self.b_cli_tank]:.1f} kg")
        print(f" servicer RCS used      : {self.rcs_prop_used:.2f} kg")
        print(f" result                 : {'SUCCESS' if ok else 'FAILED'}")
        return ok

    def save(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        hdr = ["t", "phase", "s_true", "lat_true", "s_est", "lat_est", "rel_speed",
               "svc_x", "svc_y", "svc_z", "stroke", "latched", "contact_N", "thrust_N",
               "gsat10_tank_kg", "svc_xfer_kg", "svc_prop_kg"]
        path = os.path.join(outdir, "docking_log.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(hdr)
            w.writerows(self.log)
        with open(os.path.join(outdir, "docking_events.txt"), "w") as f:
            f.write("\n".join(self.events) + "\n")
        print(f" log                    : {path}")
        return path

    def plot(self, outdir):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        L = np.array(self.log)
        t = L[:, 0]
        fig, ax = plt.subplots(3, 2, figsize=(13, 10))
        ax[0, 0].semilogy(t, np.maximum(L[:, 2], 1e-3), label="true")
        ax[0, 0].semilogy(t, np.maximum(L[:, 4], 1e-3), "--", label="rel-nav estimate")
        ax[0, 0].set_ylabel("axial range to nozzle exit [m]"); ax[0, 0].legend()
        ax[0, 1].plot(t, L[:, 3] * 100, label="true"); ax[0, 1].plot(t, L[:, 5] * 100, "--", label="est")
        ax[0, 1].set_ylabel("lateral misalignment [cm]"); ax[0, 1].legend()
        ax[1, 0].plot(t, L[:, 6] * 100); ax[1, 0].set_ylabel("relative speed [cm/s]")
        ax[1, 1].plot(t, L[:, 12], label="probe/drogue contact [N]")
        ax[1, 1].plot(t, L[:, 10] * 1000, label="probe stroke [mm]"); ax[1, 1].legend()
        ax[2, 0].plot(t, L[:, 14], label="GSAT-10 tank"); ax[2, 0].plot(t, L[:, 15], label="servicer xfer tank")
        ax[2, 0].set_ylabel("propellant [kg]"); ax[2, 0].legend(); ax[2, 0].set_xlabel("t [s]")
        ax[2, 1].step(t, L[:, 1]); ax[2, 1].set_yticks(range(len(PHASES))); ax[2, 1].set_yticklabels(PHASES, fontsize=7)
        ax[2, 1].set_xlabel("t [s]")
        for a_ in ax.flat:
            a_.grid(alpha=0.3)
        fig.suptitle("GSAT-10 passive docking & refuelling (MuJoCo)")
        fig.tight_layout()
        p = os.path.join(outdir, "docking_plots.png")
        fig.savefig(p, dpi=110)
        print(f" plots                  : {p}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--handover", help="GMAT GSAT10_Handover.txt (relative state at 50 m)")
    ap.add_argument("--viewer", action="store_true", help="open the MuJoCo 3-D viewer")
    ap.add_argument("--speed", type=float, default=10.0, help="viewer real-time factor")
    ap.add_argument("--max-time", type=float, default=3600.0, help="sim time limit [s]")
    ap.add_argument("--xfer-mass", type=float, default=300.0, help="propellant to transfer [kg]")
    ap.add_argument("--xfer-rate", type=float, default=2.0, help="time-scaled flow rate [kg/s]")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--out", default="output")
    args = ap.parse_args()

    sim = DockingSim(args)
    ok = sim.run()
    sim.save(args.out)
    if args.plot:
        sim.plot(args.out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
