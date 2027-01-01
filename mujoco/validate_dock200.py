"""
Final validation of the applied Dock X design (design/dock200_design.json).

  1. 72-case capture envelope (lateral 0-25 mm x tilt 0/2/4 deg x 5-20 mm/s),
     thrusters off, stuck-thruster disturbance after soft capture, 1.5 deg hook gate
     -> optimised slotted design vs the same design with plain petals
  2. nominal GNC docking + refuelling with 5 noise seeds

    python validate_dock200.py [--workers 12]
    python validate_dock200.py --cad      # same envelope on the CAD-built mission model
Writes output/dock200/validation.json and validation_envelope.png
"""
import argparse
import dataclasses
import itertools
import json
import os
import subprocess
import sys
from multiprocessing import Pool

import numpy as np

from peripheral_model import DOCK200

LATS = [0.0, 0.005, 0.010, 0.015, 0.020, 0.025]
TILTS = [0.0, 2.0, 4.0]
VELS = [0.005, 0.010, 0.015, 0.020]
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output", "dock200")


def _job(t):
    slit, lat, tilt, v = t
    from capture_envelope import run_case
    if slit == "cad":                     # mission model built from the CAD (slotted petals)
        r = run_case("dock200", lat, tilt, v, disturb=True, cad_model=True)
    else:
        cfg = dataclasses.replace(DOCK200, mech=dataclasses.replace(DOCK200.mech, slit=slit))
        r = run_case("dock200", lat, tilt, v, cfg=cfg, disturb=True)
    r["slit"] = slit
    return r


def cad_check(workers):
    """Same 72 cases on the CAD-built mission model -> output/dock200/validation_cad.json"""
    grid = list(itertools.product(TILTS, VELS, LATS))
    with Pool(workers) as pool:
        rows = pool.map(_job, [("cad", lat, tilt, v) for tilt, v, lat in grid])
    s = summarise(rows)
    print(f"CAD mission model (slotted)  : hard {s['hard']}/{s['n']}  soft {s['soft']}/{s['n']}  slip mean "
          f"{s['mean_slip_deg']:.2f} / max {s['max_slip_deg']:.2f} deg  peak mean {s['mean_peak_N']:.1f} / "
          f"max {s['max_peak_N']:.1f} N", flush=True)
    with open(os.path.join(OUT, "validation_cad.json"), "w") as f:
        json.dump(dict(summary=s, cases=rows), f, indent=2)
    return s


def summarise(rows):
    soft = [r for r in rows if r["soft"]]
    return dict(n=len(rows), soft=sum(r["soft"] for r in rows), hard=sum(r["hard"] for r in rows),
                mean_slip_deg=float(np.mean([r["roll_slip_deg"] for r in soft])) if soft else None,
                max_slip_deg=float(np.max([r["roll_slip_deg"] for r in soft])) if soft else None,
                mean_peak_N=float(np.mean([r["peak_N"] for r in rows])),
                max_peak_N=float(np.max([r["peak_N"] for r in rows])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--cad", action="store_true", help="only run the 72 cases on the CAD-built mission model")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if a.cad:
        cad_check(a.workers)
        return
    grid = list(itertools.product(TILTS, VELS, LATS))
    tasks = [(slit, lat, tilt, v) for slit in (True, False) for tilt, v, lat in grid]
    with Pool(a.workers) as pool:
        rows = pool.map(_job, tasks)
    res = {"slotted (optimised)": summarise([r for r in rows if r["slit"]]),
           "plain petals (same design)": summarise([r for r in rows if not r["slit"]])}
    for k, s in res.items():
        print(f"{k:28s}: hard {s['hard']}/{s['n']}  soft {s['soft']}/{s['n']}  slip mean {s['mean_slip_deg']:.2f} / "
              f"max {s['max_slip_deg']:.2f} deg  peak mean {s['mean_peak_N']:.1f} / max {s['max_peak_N']:.1f} N", flush=True)

    seeds = []
    for seed in (1, 2, 3, 4, 5):
        r = subprocess.run([sys.executable, os.path.join(HERE, "peripheral_docking_sim.py"), "--system", "dock200",
                            "--seed", str(seed), "--out", os.path.join(OUT, f"seed{seed}")],
                           capture_output=True, text=True, cwd=HERE)
        ok = "SUCCESS" in r.stdout
        peak = next((l.split(":")[1].strip() for l in r.stdout.splitlines() if "peak ring contact" in l), "?")
        lat = next((l.split("lateral")[1].split(",")[0].strip() for l in r.stdout.splitlines() if "latches closed" in l), "?")
        seeds.append(dict(seed=seed, success=ok, peak=peak, latch_lateral=lat))
        print(f"nominal seed {seed}: {'SUCCESS' if ok else 'FAILED'}  peak {peak}  latch lateral {lat}", flush=True)
    res["nominal_seeds"] = seeds
    with open(os.path.join(OUT, "validation.json"), "w") as f:
        json.dump(res, f, indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 3, figsize=(15, 8), sharey=True)
    for row_i, slit in enumerate((True, False)):
        for i, tilt in enumerate(TILTS):
            g = np.zeros((len(VELS), len(LATS)))
            for r in rows:
                if r["slit"] == slit and r["tilt_deg"] == tilt:
                    g[VELS.index(r["v_mm_s"] / 1e3), LATS.index(r["lat_mm"] / 1e3)] = 2 if r["hard"] else (1 if r["soft"] else 0)
            axx = ax[row_i, i]
            axx.imshow(g, origin="lower", cmap="RdYlGn", vmin=0, vmax=2, aspect="auto")
            axx.set_xticks(range(len(LATS)), [f"{l*1e3:.0f}" for l in LATS])
            axx.set_yticks(range(len(VELS)), [f"{v*1e3:.0f}" for v in VELS])
            for (yi, xi), val in np.ndenumerate(g):
                axx.text(xi, yi, ["miss", "soft", "HARD"][int(val)], ha="center", va="center", fontsize=8)
            axx.set_title(f"{'SLOTTED + pins' if slit else 'plain petals'} - tilt {tilt:.0f} deg")
            if row_i == 1:
                axx.set_xlabel("lateral offset at contact [mm]")
        ax[row_i, 0].set_ylabel("closing speed [mm/s]")
    fig.suptitle("Dock X capture envelope with stuck-thruster disturbance (thrusters off; HARD = hooks closed within 1.5 deg roll)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "validation_envelope.png"), dpi=110)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
