"""
Dock X mission (and IDSS / SPADEX baselines) in NEWTON (NVIDIA Warp, MuJoCo-Warp solver).

    ..\\.venv-gpu\\Scripts\\python newton_dock200.py                     # mission, CAD model, GMAT hand-over, GPU
    ..\\.venv-gpu\\Scripts\\python newton_dock200.py --system idss       # baseline
    ..\\.venv-gpu\\Scripts\\python newton_dock200.py --device cpu        # Warp CPU device
    ..\\.venv-gpu\\Scripts\\python newton_dock200.py --solver xpbd       # Newton's own XPBD solver instead
    ..\\.venv-gpu\\Scripts\\python newton_dock200.py --viewer            # OpenGL viewer, camera follows the rings, 5x real time

Same model (MJCF from mujoco/dock200_cad_model.py / peripheral_model.py), same GMAT
hand-over and the same GNC / Kalman filter / CW forces / capture state machine /
refuelling sequence as the MuJoCo and Genesis runs (multiphysics/mission_core.py).

Engine mapping
    model      : ModelBuilder.add_mjcf (CAD meshes visual, ring/petal/pin primitives collide)
    solver     : SolverMuJoCo (MuJoCo-Warp on the GPU); contacts from Newton's collision pipeline
    stepping   : the 10 Hz GNC tick is one CUDA-graph replay of 100 x 1 ms substeps
                 (20 x 5 ms while the rings are far apart and nothing is latched)
    Stewart ring compliance, ring drive, hook drive, probe : the MJCF joint springs /
                 dampers / position actuators, integrated by the solver; stiffened 15x
                 after capture through model.joint_stiffness
    latches / hooks : the MJCF weld equalities, enabled at the current relative pose
                 through model.mujoco.equality_constraint_relpose / _enabled
    contact force : CONTACT_F observable, summed for capture-ring vs target-port shapes
                 by a Warp kernel inside the graph (peak over the tick)
    propellant transfer : model.body_mass / body_inertia + notify_model_changed
Outputs: multiphysics/output/newton/<system>/
"""
import argparse
import os
import re
import sys
import time

import numpy as np
import warp as wp

from mission_core import Mission, leg_sites, qmat, qmul, qconj, scenario

HERE = os.path.dirname(os.path.abspath(__file__))
wp.config.quiet = True
if os.environ.get("NEWTON_DEBUG"):
    wp.config.verify_cuda = True          # check every launch (graphs off: set NEWTON_NOGRAPH=1)


@wp.kernel
def ring_port_force(count: wp.array(dtype=wp.int32), s0: wp.array(dtype=wp.int32), s1: wp.array(dtype=wp.int32),
                    f: wp.array(dtype=wp.spatial_vector), nrm: wp.array(dtype=wp.vec3),
                    shape_body: wp.array(dtype=wp.int32), ba: wp.int32, bb: wp.int32, slot: wp.int32,
                    acc: wp.array(dtype=wp.float32)):
    i = wp.tid()
    if i >= count[0]:
        return
    ns = shape_body.shape[0]
    if s0[i] < 0 or s1[i] < 0 or s0[i] >= ns or s1[i] >= ns or i >= f.shape[0] or i >= nrm.shape[0]:
        return
    a = shape_body[s0[i]]
    b = shape_body[s1[i]]
    if (a == ba and b == bb) or (a == bb and b == ba):
        fl = wp.spatial_top(f[i])
        wp.atomic_add(acc, slot, wp.abs(wp.dot(fl, nrm[i])))


def newton_xml(xml):
    """Keep joint springs/dampers and the 3 position actuators (ring drive, hook motor, probe drive);
    drop tendons and the thruster/torque 'general' actuators (applied as body wrenches)."""
    out = re.sub(r"<tendon>.*?</tendon>", "", xml, flags=re.S)
    out = re.sub(r"\s*<general [^>]*/>", "", out)
    # Newton's viewer hides collision shapes: give each bus box a visual twin
    out = re.sub(r'(<geom class="bus_col"([^>]*)/>)', lambda mm: mm.group(1) + f'<geom class="visual"{mm.group(2)}/>', out)
    return out


class NewtonBackend:
    native_joints = True

    def __init__(self, sc, device="cuda:0", solver="mujoco", fine_dt=None, far_dt=0.005, contacts="newton"):
        import newton
        self.newton = newton
        cfg = sc["cfg"]
        self.device = device
        b = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        path = os.path.join(HERE, "models", f"{sc['system']}_newton.xml")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(newton_xml(sc["xml"]))
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            b.add_mjcf(path, visual_classes=("visual", "cad", "lump"), collider_classes=("bus_col", "dock_col"),
                       no_class_as_colliders=False, collapse_fixed_joints=False, enable_self_collisions=True)
        with wp.ScopedDevice(device):
            self.model = m = b.finalize()
        short = lambda s: s.split("/")[-1]
        self.body = {short(l): i for i, l in enumerate(m.body_label)}
        qs, qds = m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        self.qi, self.qdi = {}, {}
        for j, lab in enumerate(m.joint_label):
            name = short(lab)
            if name.startswith("scs_x"):                       # the 6 SCS axes are merged into one D6 joint
                for k, ax in enumerate(("scs_x", "scs_y", "scs_z", "scs_rx", "scs_ry", "scs_rz")):
                    self.qi[ax], self.qdi[ax] = qs[j] + k, qds[j] + k
            else:
                self.qi[name], self.qdi[name] = qs[j], qds[j]
        self.fine_dt, self.far_dt = fine_dt or cfg.timestep, far_dt
        with wp.ScopedDevice(device):
            if solver == "mujoco":
                import warnings as _w
                with _w.catch_warnings():
                    _w.simplefilter("ignore")
                    self.solver = newton.solvers.SolverMuJoCo(
                        m, use_mujoco_cpu=False, solver="newton", integrator="implicitfast", cone="elliptic",
                        impratio=5, iterations=50, ls_iterations=20, use_mujoco_contacts=(contacts == "mujoco"),
                        njmax=int(os.environ.get("NEWTON_NJMAX", 6000)), nconmax=int(os.environ.get("NEWTON_NCONMAX", 3000)))
                if contacts == "mujoco":
                    self.cp = newton.CollisionPipeline(m, rigid_contact_max=self.solver.get_max_contact_count(),
                                                       soft_contact_max=0)
                else:      # Newton's own collision pipeline: fills the contact arrays, honours the 1 mm margin
                    self.cp = newton.CollisionPipeline(m)
            else:
                self.solver = newton.solvers.SolverXPBD(m, iterations=10)
                self.cp = newton.CollisionPipeline(m)
            self.contacts = self.cp.contacts()
            self.newton_contacts = solver != "mujoco" or contacts == "newton"
            self.obs = self.solver.observables(contacts=self.contacts, kinds={self.solver.ObservableKind.CONTACT_F})
            self.s0, self.s1, self.ctl = m.state(), m.state(), m.control()
            # initial velocities and ring extension (as the MuJoCo sims)
            q, qd = m.joint_q.numpy(), m.joint_qd.numpy()
            q[self.qi["scs_z"]] = 0.0 if sc.get("stow_ring") else cfg.mech.ext
            c0, t0 = self.qdi["chaser_free"], self.qdi["target_free"]
            qd[c0:c0 + 3] = sc["vel"]
            qd[t0 + 3:t0 + 6] = np.radians([0.002, -0.001, 0.0015])
            self.s0.joint_q.assign(q)
            self.s0.joint_qd.assign(qd)
            newton.eval_fk(m, self.s0.joint_q, self.s0.joint_qd, self.s0)
            self.ext_f = wp.zeros(m.body_count, dtype=wp.spatial_vector)
            self.acc = wp.zeros(max(int(round(0.1 / self.fine_dt)), int(round(0.1 / far_dt))), dtype=wp.float32)
            tq = self.ctl.joint_target_q.numpy() if self.ctl.joint_target_q is not None else None
            self.tq = tq
        self.shape_body = m.shape_body
        self.com = m.body_com.numpy().astype(float)
        self.ring_b, self.port_b = self.body["scs_ring"], self.body["tgt_port"]
        self.F = np.zeros((m.body_count, 6))
        self.k_set = None
        self.pending_mass = {}
        self.k0 = m.joint_stiffness.numpy().copy()
        eq_b1 = m.mujoco.equality_constraint_body1.numpy()
        self.eq = {}
        for i, b1 in enumerate(eq_b1):
            self.eq["soft_capture" if b1 == self.ring_b else "hard_capture"] = i
        self.graphs = {}
        self.t = 0.0
        self.legs_b, self.legs_r = leg_sites() if "hook_ring" in self.body else (None, None)
        self.refresh()

    # ---------------------------------------------------------------- state
    def refresh(self):
        bq, bqd = self.s0.body_q.numpy(), self.s0.body_qd.numpy()
        self.P = bq[:, :3].astype(float)
        self.Q = bq[:, [6, 3, 4, 5]].astype(float)        # warp xyzw -> wxyz
        self.V, self.W = bqd[:, :3].astype(float), bqd[:, 3:].astype(float)
        self.q, self.qd = self.s0.joint_q.numpy(), self.s0.joint_qd.numpy()

    @property
    def time(self):
        return self.t

    def pose(self, b):
        i = self.body[b]
        return self.P[i], self.Q[i]

    def vel(self, b):
        i = self.body[b]
        p, qq = self.pose(b)
        com = self.com[i]
        # body_qd linear velocity is at the CoM; the controller uses the body-frame origin
        return self.V[i] - np.cross(self.W[i], qmat(qq) @ com), self.W[i]

    def mass(self, b):
        return float(self.model.body_mass.numpy()[self.body[b]])

    def set_mass(self, b, mval):
        self.pending_mass[self.body[b]] = mval
        return True

    def joint(self, name):
        return float(self.q[self.qi[name]]), float(self.qd[self.qdi[name]])

    def add_wrench(self, b, f, t):
        i = self.body[b]
        self.F[i, :3] += f
        self.F[i, 3:] += t

    def set_compliance(self, k):
        key = tuple(round(k[a], 6) for a in ("x", "y", "rx", "ry", "rz"))
        if key == self.k_set:
            return
        self.k_set = key
        ks = self.k0.copy()
        for a in ("x", "y", "rx", "ry", "rz"):
            ks[self.qdi["scs_" + a]] = k[a]
        self.model.joint_stiffness.assign(ks.astype(np.float32))
        self.solver.notify_model_changed(self.newton.ModelFlags.JOINT_DOF_PROPERTIES)

    def set_targets(self, d):
        if self.tq is None:
            return
        changed = False
        for name, v in d.items():
            if name in self.qi and abs(self.tq[self.qi[name]] - v) > 1e-12:
                self.tq[self.qi[name]] = v
                changed = True
        if changed:
            self.ctl.joint_target_q.assign(self.tq)

    def weld(self, name, on):
        if name not in self.eq:
            return
        i = self.eq[name]
        mj = self.model.mujoco
        en = mj.equality_constraint_enabled.numpy()
        if on:
            b1 = int(mj.equality_constraint_body1.numpy()[i])
            b2 = int(mj.equality_constraint_body2.numpy()[i])
            p1, q1 = self.P[b1], self.Q[b1]
            p2, q2 = self.P[b2], self.Q[b2]
            rp = qmat(q1).T @ (p2 - p1)
            rq = qmul(qconj(q1), q2)
            rel = mj.equality_constraint_relpose.numpy()
            rel[i] = [rp[0], rp[1], rp[2], rq[1], rq[2], rq[3], rq[0]]
            mj.equality_constraint_relpose.assign(rel)
        en[i] = bool(on)
        mj.equality_constraint_enabled.assign(en)
        self.solver.notify_model_changed(self.newton.ModelFlags.CONSTRAINT_PROPERTIES)

    def open_viewer(self, headless=False, speed=5.0, follow=True, width=1600, height=900):
        import newton.viewer
        self.viewer = newton.viewer.ViewerGL(width=width, height=height, headless=headless)
        self.viewer.set_model(self.model)
        self.speed, self.follow = speed, follow
        self.wall0, self.sim0 = time.time(), self.t

    def render(self, mission):
        """Called at 10 Hz by Mission.run."""
        v = getattr(self, "viewer", None)
        if v is None:
            return True
        if not v.is_running():
            return False
        if self.follow:
            from mission_core import follow_view
            look, pos, fwd = follow_view(self)
            v.set_camera(wp.vec3(*pos), pitch=float(np.degrees(np.arcsin(fwd[2]))),
                         yaw=float(np.degrees(np.arctan2(fwd[1], fwd[0]))))
        v.begin_frame(self.t)
        v.log_state(self.s0)
        v.end_frame()
        if self.speed and self.speed > 0:                    # pace to speed x real time
            lag = (self.t - self.sim0) / self.speed - (time.time() - self.wall0)
            if lag > 0:
                time.sleep(min(lag, 0.5))
        return True

    def leg_lengths(self):
        if self.legs_b is None:
            return None
        pb, qb = self.pose("scs_base")
        pr, qr = self.pose("scs_ring")
        return np.linalg.norm((pr + self.legs_r @ qmat(qr).T) - (pb + self.legs_b @ qmat(qb).T), axis=1)

    # ---------------------------------------------------------------- stepping
    def _flush_mass(self):
        if not self.pending_mass:
            return
        m = self.model
        mass, inv = m.body_mass.numpy(), m.body_inv_mass.numpy()
        I, Iinv = m.body_inertia.numpy(), m.body_inv_inertia.numpy()
        for i, mv in self.pending_mass.items():
            s = mv / mass[i]
            mass[i], inv[i] = mv, 1.0 / mv
            I[i] *= s
            Iinv[i] /= s
        m.body_mass.assign(mass)
        m.body_inv_mass.assign(inv)
        m.body_inertia.assign(I)
        m.body_inv_inertia.assign(Iinv)
        self.solver.notify_model_changed(self.newton.ModelFlags.BODY_INERTIAL_PROPERTIES)
        self.pending_mass = {}

    def _substeps(self, n, dt):
        self.acc.zero_()
        for k in range(n):
            wp.copy(self.s0.body_f, self.ext_f)
            if self.newton_contacts:
                self.cp.collide(self.s0, self.contacts)
            self.solver.step(self.s0, self.s1, self.ctl, self.contacts, dt, observables=self.obs)
            wp.launch(ring_port_force, dim=self.contacts.rigid_contact_max,
                      inputs=[self.contacts.rigid_contact_count, self.contacts.rigid_contact_shape0,
                              self.contacts.rigid_contact_shape1, self.obs.contact_f, self.contacts.rigid_contact_normal,
                              self.shape_body, self.ring_b, self.port_b, k, self.acc])
            self.s0, self.s1 = self.s1, self.s0

    def advance(self, dt_tick, fine):
        with wp.ScopedDevice(self.device):
            self._flush_mass()
            near = np.linalg.norm(self.pose("scs_ring")[0] - self.pose("tgt_port")[0]) < 0.3
            dt = self.fine_dt if (fine or near) else self.far_dt
            n = int(round(dt_tick / dt))
            n += n % 2                                         # even: the state buffers swap back
            self.ext_f.assign(self.F.astype(np.float32))
            self.F[:] = 0.0
            if self.device.startswith("cuda") and not os.environ.get("NEWTON_NOGRAPH"):
                key = (n, dt)
                if key not in self.graphs:
                    self._substeps(n, dt)                      # warm-up (kernel compile) outside the capture
                    with wp.ScopedCapture() as cap:
                        self._substeps(n, dt)
                    self.graphs[key] = cap.graph
                    self.t += n * dt                          # the warm-up pass advanced the state too
                wp.capture_launch(self.graphs[key])
            else:
                self._substeps(n, dt)
            self.t += n * dt
            self.refresh()
            return float(self.acc.numpy()[:n].max())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--system", choices=["dock200", "idss", "spadex"], default="dock200")
    ap.add_argument("--handover", default="auto", help="GMAT hand-over file (default: gmat/output/)")
    ap.add_argument("--no-handover", action="store_true")
    ap.add_argument("--device", default="cuda:0", help="cuda:0 or cpu")
    ap.add_argument("--solver", choices=["mujoco", "xpbd"], default="mujoco")
    ap.add_argument("--contacts", choices=["newton", "mujoco"], default="newton",
                    help="collision detection: Newton's pipeline (default) or MuJoCo-Warp's native one")
    ap.add_argument("--viewer", action="store_true", help="open the Newton OpenGL viewer (camera follows the rings)")
    ap.add_argument("--speed", type=float, default=5.0, help="viewer: x real time (0 = as fast as possible)")
    ap.add_argument("--free-camera", action="store_true", help="viewer: do not move the camera")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-time", type=float, default=4000.0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    sc = scenario(a.system, None if a.no_handover else a.handover, a.seed)
    t = time.time()
    be = NewtonBackend(sc, a.device, a.solver, contacts=a.contacts)
    print(f"[newton] model + {a.solver} solver ready in {time.time()-t:.0f} s on {a.device}")
    if a.viewer:
        be.open_viewer(speed=a.speed, follow=not a.free_camera)
    mis = Mission(be, sc, "Newton")
    ok = mis.run(a.max_time)
    mis.save(a.out or os.path.join(HERE, "output", "newton", a.system))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
