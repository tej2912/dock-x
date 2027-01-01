"""
Capture-envelope sweep for the peripheral docking systems (default: Dock X).

Each case starts the chaser's ring 10 cm from the target ring with a given
lateral offset, tilt and closing speed, thrusters OFF (pure mechanism
capture), and runs until hard capture or timeout.

    python capture_envelope.py                    # Dock X
    python capture_envelope.py --system spadex
Writes output/<system>/capture_envelope.{csv,png}
"""
import argparse
import csv
import itertools
import math
import os
from types import SimpleNamespace

import numpy as np
import mujoco

from docking_sim import quat_from_axis_angle, quat_mul
from peripheral_docking_sim import PeripheralDockingSim


DIST_T0, DIST_DUR = 1.0, 5.0         # disturbance starts 1 s after soft capture, lasts 5 s
DIST_TORQUE, DIST_FORCE = 0.10, 1.0  # N m about the docking axis, N lateral (stuck-thruster case)


def run_case(system, lat, tilt_deg, v_close, t_max=240.0, cfg=None, disturb=False, seed=7, cad_model=False):
    """cad_model=True runs the Dock X mission model built from the CAD (dock200_cad_model.py:
    CAD masses/inertias, hook drive, probe) instead of the parametric model used by the optimiser."""
    import dataclasses
    from peripheral_model import BASELINES
    cfg = dataclasses.replace(cfg or BASELINES[system], cad_visual=False)   # headless: no CAD meshes
    args = SimpleNamespace(system=system, seed=seed, handover=None, viewer=False, speed=1,
                           max_time=1e9, plot=False, out=None, cfg=cfg)
    if cad_model:
        from dock200_mission_sim import Dock200MissionSim
        sim = Dock200MissionSim(args)
    else:
        sim = PeripheralDockingSim(args)
    m, d, cfg = sim.m, sim.d, sim.cfg
    Rt = d.site_xmat[sim.s_tring].reshape(3, 3)
    axis, lat_dir = Rt[:, 2], Rt[:, 0]
    # chaser attitude: nominal (opposite the target port) + tilt about the lateral axis
    q_nom = d.xquat[sim.b_tgt].copy()
    q_nom = quat_mul(q_nom, np.array([0.0, 0.0, 0.0, 1.0]))
    q = quat_mul(quat_from_axis_angle(Rt[:, 1], math.radians(tilt_deg)), q_nom)
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q)
    R = R.reshape(3, 3)
    ring_c = d.site_xpos[sim.s_tring] + axis * (0.10 + 2 * cfg.mech.ring_r) + lat_dir * lat
    pos = ring_c - R @ sim.ring_off
    qa, va = m.jnt_qposadr[sim.j_chs], m.jnt_dofadr[sim.j_chs]
    d.qpos[qa:qa + 3], d.qpos[qa + 3:qa + 7] = pos, q
    d.qvel[va:va + 6] = 0.0
    d.qvel[va:va + 3] = -axis * v_close
    tv = m.jnt_dofadr[sim.j_tgt]
    d.qvel[tv:tv + 6] = 0.0
    mujoco.mj_forward(m, d)
    sim.phase, sim.t_phase = "CONTACT", 0.0
    sim.ctrl[:] = 0.0
    sim.events = []
    import builtins
    _print = builtins.print
    builtins.print = lambda *a, **k: None          # silence per-case event lines
    roll_slip = 0.0
    roll_ref = None
    unstable = False
    try:
        t0 = d.time
        while d.time - t0 < t_max and sim.phase not in ("HARD_CAPTURE", "MATED", "ABORT"):
            sim.ext_wrench[:] = 0.0
            if sim.soft_time is not None:
                if roll_ref is None:
                    roll_ref = sim.roll_error_deg()
                ts = d.time - sim.soft_time
                if disturb and DIST_T0 <= ts < DIST_T0 + DIST_DUR:
                    Rt = d.site_xmat[sim.s_tring].reshape(3, 3)
                    sim.ext_wrench[3:] = DIST_TORQUE * Rt[:, 2]
                    sim.ext_wrench[:3] = DIST_FORCE * Rt[:, 0]
                roll_slip = max(roll_slip, abs(sim.roll_error_deg() - roll_ref))
            t_prev = d.time
            sim.step()
            # MuJoCo resets mjData (time -> 0) when the integration diverges: without this
            # guard the t_max test never triggers and the case loops forever.
            if d.time < t_prev or d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number > 0                     or not np.isfinite(d.qpos).all():
                unstable = True
                break
    finally:
        builtins.print = _print
    if unstable:
        sim.hard_time = None
    return dict(lat_mm=lat * 1e3, tilt_deg=tilt_deg, v_mm_s=v_close * 1e3, unstable=unstable,
                soft=sim.soft_time is not None, hard=sim.hard_time is not None,
                peak_N=sim.peak_force, roll_slip_deg=roll_slip,
                t_hard=(sim.hard_time - t0) if sim.hard_time is not None else None)


def _job(t):
    system, lat, tilt, v, disturb = t
    return run_case(system, lat, tilt, v, disturb=disturb)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--system", default="dock200")
    ap.add_argument("--disturb", action="store_true", help="stuck-thruster test after soft capture")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args()
    lats = [0.0, 0.005, 0.010, 0.015, 0.020, 0.025]
    tilts = [0.0, 2.0, 4.0]
    vels = [0.005, 0.010, 0.015, 0.020]
    grid_cases = list(itertools.product(tilts, vels, lats))
    from multiprocessing import Pool
    with Pool(a.workers) as pool:
        rows = pool.map(_job, [(a.system, lat, tilt, v, a.disturb) for tilt, v, lat in grid_cases])
    for r in rows:
        print(f"tilt {r['tilt_deg']:3.0f} deg  v {r['v_mm_s']:4.0f} mm/s  lat {r['lat_mm']:4.0f} mm  ->  "
              f"{'HARD' if r['hard'] else ('soft' if r['soft'] else 'miss')}  peak {r['peak_N']:6.1f} N"
              f"  roll slip {r['roll_slip_deg']:.2f} deg")
    n = len(rows)
    print(f"\nhard capture {sum(r['hard'] for r in rows)}/{n}, soft {sum(r['soft'] for r in rows)}/{n}"
          + (", disturbance applied" if a.disturb else ""))
    out = os.path.join("output", a.system)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "capture_envelope.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, len(tilts), figsize=(5 * len(tilts), 4.2), sharey=True)
    for i, tilt in enumerate(tilts):
        grid = np.zeros((len(vels), len(lats)))
        for r in rows:
            if r["tilt_deg"] == tilt:
                grid[vels.index(r["v_mm_s"] / 1e3), lats.index(r["lat_mm"] / 1e3)] = 2 if r["hard"] else (1 if r["soft"] else 0)
        ax[i].imshow(grid, origin="lower", cmap="RdYlGn", vmin=0, vmax=2, aspect="auto")
        ax[i].set_xticks(range(len(lats)), [f"{l*1e3:.0f}" for l in lats])
        ax[i].set_yticks(range(len(vels)), [f"{v*1e3:.0f}" for v in vels])
        ax[i].set_xlabel("lateral offset at contact [mm]")
        ax[i].set_title(f"tilt {tilt:.0f} deg")
        for (yi, xi), val in np.ndenumerate(grid):
            ax[i].text(xi, yi, ["miss", "soft", "HARD"][int(val)], ha="center", va="center", fontsize=8)
    ax[0].set_ylabel("closing speed [mm/s]")
    fig.suptitle(f"{'Dock X' if a.system == 'dock200' else a.system.upper()} capture envelope (thrusters off{', stuck-thruster disturbance' if a.disturb else ''}; green = hard capture)")
    fig.tight_layout()
    p = os.path.join(out, "capture_envelope.png")
    fig.savefig(p, dpi=110)
    print("wrote", p)


if __name__ == "__main__":
    main()
