"""
Dock X mission (and IDSS / SPADEX baselines) in GENESIS.

    ..\\.venv-gpu\\Scripts\\python genesis_dock200.py                     # mission, CAD model, GMAT hand-over
    ..\\.venv-gpu\\Scripts\\python genesis_dock200.py --system spadex     # baseline
    ..\\.venv-gpu\\Scripts\\python genesis_dock200.py --viewer            # Genesis viewer, camera follows the rings, 5x real time
    ..\\.venv-gpu\\Scripts\\python genesis_dock200.py --viewer --speed 0  # viewer, as fast as the sim runs
    ..\\.venv-gpu\\Scripts\\python genesis_dock200.py --backend gpu       # GPU (slower for ONE env; see README)

Same model (the MJCF exported from mujoco/dock200_cad_model.py or peripheral_model.py),
same GMAT hand-over, same GNC / Kalman filter / Clohessy-Wiltshire forces / capture
state machine / refuelling sequence as the MuJoCo sims (multiphysics/mission_core.py).

Engine mapping
    model      : gs.morphs.MJCF (CAD meshes are visual, ring/petal/pin primitives collide)
    thrusters, CW forces, target ADCS : rigid_solver.apply_links_external_wrench (link CoM)
    Stewart ring compliance, ring drive, hook drive, probe : explicit spring-damper joint
                 forces every step (control_dofs_force), stiffened 15x after capture
    latches / hooks : rigid_solver.add_weld_constraint at the current relative pose
                 (rigid weld; the MuJoCo model's soft-capture weld lets the rotation slip
                 slightly, torquescale 0.02)
    propellant transfer : set_links_mass on the tank links
Outputs: multiphysics/output/genesis/<system>/
"""
import argparse
import os
import sys
import time

import numpy as np

from mission_core import Mission, leg_sites, scenario, strip_for_engine

HERE = os.path.dirname(os.path.abspath(__file__))


class GenesisBackend:
    def __init__(self, sc, backend="cpu", viewer=False, speed=5.0, follow=True):
        import genesis as gs
        import torch
        self.gs, self.torch = gs, torch
        cfg = sc["cfg"]
        gs.init(backend=gs.gpu if backend == "gpu" else gs.cpu, precision="64", logging_level="warning")
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=cfg.timestep, gravity=(0.0, 0.0, 0.0)),
            rigid_options=gs.options.RigidOptions(enable_self_collision=True, max_dynamic_constraints=4,
                                                  friction_cone=gs.friction_cone.elliptic),
            viewer_options=gs.options.ViewerOptions(
                res=(1600, 900), refresh_rate=30, camera_fov=40, camera_up=(0.0, 0.0, 1.0),
                camera_pos=tuple(sc["chs_pos"] + np.array([-6.0, 3.0, 2.0])), camera_lookat=(0.0, -5.0, 0.0),
                realtime_factor=(speed if speed and speed > 0 else None)),     # None = as fast as possible
            show_viewer=viewer)
        self.viewer_on, self.follow = viewer, follow
        xml = strip_for_engine(sc["xml"], keep_equality=False)
        path = os.path.join(HERE, "models", f"{sc['system']}_genesis.xml")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(xml)
        self.ent = self.scene.add_entity(gs.morphs.MJCF(file=path, align=False))   # align=False: tank masses can change at runtime
        t = time.time()
        self.scene.build()
        print(f"[genesis] scene built in {time.time()-t:.0f} s ({backend.upper()} backend, float64)")
        e = self.ent
        self.link = {l.name: i for i, l in enumerate(e.links)}
        self.gidx = {l.name: l.idx for l in e.links}
        self.dof = {j.name: j.dof_start - e.dof_start for j in e.joints}
        self.solver = self.scene.sim.rigid_solver
        self.welds = {}
        self.dt = cfg.timestep
        self.t = 0.0
        self.names = [l.name for l in e.links]
        # initial velocities / ring extension (as the MuJoCo sims)
        v = np.zeros(e.n_dofs)
        v[self.dof["chaser_free"]:self.dof["chaser_free"] + 3] = sc["vel"]
        v[self.dof["target_free"] + 3:self.dof["target_free"] + 6] = np.radians([0.002, -0.001, 0.0015])
        e.set_dofs_velocity(v)
        e.set_dofs_position(np.array([0.0 if sc.get("stow_ring") else cfg.mech.ext]), [self.dof["scs_z"]])
        self.jf = np.zeros(e.n_dofs)
        self.F = np.zeros((len(self.names), 3))
        self.T = np.zeros((len(self.names), 3))
        self.legs_b, self.legs_r = leg_sites() if "hook_ring" in self.link else (None, None)
        self.near = False
        self.ring_links = {self.gidx["scs_ring"]}
        self.port_links = {self.gidx["tgt_port"]}
        self.refresh()

    def _np(self, x):
        return x.detach().cpu().numpy() if hasattr(x, "detach") else np.asarray(x)

    def refresh(self):
        e = self.ent
        self.P = self._np(e.get_links_pos())
        self.Q = self._np(e.get_links_quat())
        self.V = self._np(e.get_links_vel())
        self.W = self._np(e.get_links_ang())
        self.q = self._np(e.get_dofs_position())
        self.qd = self._np(e.get_dofs_velocity())

    # ---- Backend interface
    @property
    def time(self):
        return self.t

    def pose(self, b):
        i = self.link[b]
        return self.P[i], self.Q[i]

    def vel(self, b):
        i = self.link[b]
        return self.V[i], self.W[i]

    def mass(self, b):
        return float(self.ent.links[self.link[b]].get_mass())

    def set_mass(self, b, m):
        self.ent.set_links_mass(np.array([m]), [self.link[b]])
        return True

    def joint(self, name):
        i = self.dof[name]
        return float(self.q[i]), float(self.qd[i])

    def set_joint_force(self, name, f):
        self.jf[self.dof[name]] = f

    def add_wrench(self, b, f, t):
        i = self.link[b]
        self.F[i] += f
        self.T[i] += t

    def weld(self, name, on):
        pair = ("scs_ring", "tgt_port") if name == "soft_capture" else ("chaser", "target")
        a, b = self.gidx[pair[0]], self.gidx[pair[1]]
        if on and name not in self.welds:
            self.solver.add_weld_constraint(a, b)
            self.welds[name] = (a, b)
        elif not on and name in self.welds:
            self.solver.delete_weld_constraint(*self.welds.pop(name))

    def contact_force(self):
        if not self.near:
            return 0.0
        c = self.ent.get_contacts()
        la, lb = self._np(c["link_a"]), self._np(c["link_b"])
        if len(la) == 0:
            return 0.0
        fa = self._np(c["force_a"])
        sel = np.array([(x in self.ring_links and y in self.port_links) or (y in self.ring_links and x in self.port_links)
                        for x, y in zip(la, lb)])
        return float(np.linalg.norm(fa[sel], axis=1).sum()) if sel.any() else 0.0

    def render(self, mission):
        """Called at 10 Hz by Mission.run: keep the camera on the docking rings."""
        if not self.viewer_on:
            return True
        v = self.scene.viewer
        if hasattr(v, "is_alive") and not v.is_alive():
            return False
        if self.follow:
            from mission_core import follow_view
            look, pos, _ = follow_view(self)
            v.set_camera_pose(pos=pos, lookat=look)
        return True

    def leg_lengths(self):
        if self.legs_b is None:
            return None
        from mission_core import qmat
        pb, qb = self.pose("scs_base")
        pr, qr = self.pose("scs_ring")
        a = pb + self.legs_b @ qmat(qb).T
        b = pr + self.legs_r @ qmat(qr).T
        return np.linalg.norm(b - a, axis=1)

    def step(self):
        e = self.ent
        e.control_dofs_force(self.jf)
        links = [self.gidx[n] for n in self.names]
        self.solver.apply_links_external_wrench(force=self.F, torque=self.T, links_idx=links,
                                                ref=self.gs.link_ref_frame.link_COM)
        self.scene.step()
        self.t += self.dt
        self.F[:] = 0.0
        self.T[:] = 0.0
        self.jf[:] = 0.0
        self.refresh()
        self.near = np.linalg.norm(self.pose("scs_ring")[0] - self.pose("tgt_port")[0]) < 0.25


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--system", choices=["dock200", "idss", "spadex"], default="dock200")
    ap.add_argument("--handover", default="auto", help="GMAT hand-over file (default: gmat/output/)")
    ap.add_argument("--no-handover", action="store_true")
    ap.add_argument("--backend", choices=["cpu", "gpu"], default="cpu")
    ap.add_argument("--viewer", action="store_true", help="open the Genesis viewer (camera follows the rings)")
    ap.add_argument("--speed", type=float, default=5.0, help="viewer: x real time (0 = as fast as possible)")
    ap.add_argument("--free-camera", action="store_true", help="viewer: do not move the camera")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-time", type=float, default=4000.0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    sc = scenario(a.system, None if a.no_handover else a.handover, a.seed)
    be = GenesisBackend(sc, a.backend, a.viewer, a.speed, not a.free_camera)
    mis = Mission(be, sc, "Genesis")
    ok = mis.run(a.max_time)
    mis.save(a.out or os.path.join(HERE, "output", "genesis", a.system))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
