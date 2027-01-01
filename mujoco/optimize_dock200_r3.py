"""
Round 3: robust local refinement of Dock X around the round-2 optimum.

Harder test set than rounds 1-2:
    lateral 0/8/16/24/32 mm x tilt 0/2.5/5 deg x closing 5/12/20 mm/s x 2 noise seeds
    = 90 thrusters-off capture cases, each with the 5 s stuck-thruster disturbance
      after soft capture (0.1 N m roll + 1 N lateral) and the 1.5 deg hook roll gate.

Search: (mu, lambda) evolution strategy in normalised parameter space, starting
from the round-2 top designs, step size shrinking each generation.
Score and constraints are identical to optimize_dock200.py (round 2).

    python optimize_dock200_r3.py [--gens 3] [--lam 16] [--workers 22]
    python optimize_dock200_r3.py --cad --parents output/dock200/optimisation_r4.csv --tag final
        (final round: same search, evaluated on the CAD-built mission model)
Writes output/dock200/optimisation_r3.{csv,json}
"""
import argparse
import csv
import itertools
import json
import math
import os
import time
from multiprocessing import Pool

import numpy as np

from optimize_dock200 import SPACE, T_MAX, feasible, make_cfg, score, row

CASES = list(itertools.product([0.0, 0.008, 0.016, 0.024, 0.032], [0.0, 2.5, 5.0],
                               [0.005, 0.012, 0.020], [7, 11]))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "output", "dock200")


def to_unit(p):
    u = {}
    for k, (lo, hi, lg) in SPACE.items():
        u[k] = (math.log(p[k]) - math.log(lo)) / (math.log(hi) - math.log(lo)) if lg else (p[k] - lo) / (hi - lo)
    return u


def from_unit(u):
    p = {}
    for k, (lo, hi, lg) in SPACE.items():
        x = float(np.clip(u[k], 0.0, 1.0))
        p[k] = math.exp(math.log(lo) + x * (math.log(hi) - math.log(lo))) if lg else lo + x * (hi - lo)
    return p


def _worker(task):
    di, params, case, cad = task
    from capture_envelope import run_case
    lat, tilt, v, seed = case
    return di, run_case("dock200", lat, tilt, v, t_max=T_MAX, cfg=make_cfg(params), disturb=True, seed=seed,
                        cad_model=cad)


CAD = False          # --cad: evaluate on the CAD-built mission model (dock200_cad_model.py)


def evaluate(designs, pool):
    tasks = [(i, d, c, CAD) for i, d in enumerate(designs) for c in CASES]
    res = {i: [] for i in range(len(designs))}
    for di, r in pool.imap_unordered(_worker, tasks, chunksize=1):
        res[di].append(r)
    return [res[i] for i in range(len(designs))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=3)
    ap.add_argument("--lam", type=int, default=16)
    ap.add_argument("--mu", type=int, default=4)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--parents", default=os.path.join(OUT, "optimisation_r2.csv"), help="csv of previous round")
    ap.add_argument("--tag", default="r3", help="output name tag (optimisation_<tag>.csv/json)")
    ap.add_argument("--sigmas", default="0.10,0.06,0.035,0.02")
    ap.add_argument("--cad", action="store_true", help="evaluate on the CAD-built mission model (CAD masses/inertia)")
    ap.add_argument("--reuse-parents", action="store_true", help="take the parents' scores from --parents instead of re-running them")
    a = ap.parse_args()
    global CAD
    CAD = a.cad
    rng = np.random.default_rng(a.seed)
    t0 = time.time()

    with open(a.parents) as f:
        r2 = [r for r in csv.DictReader(f)]
    r2.sort(key=lambda r: -float(r["score"]))
    parents = [{k: float(r[k]) for k in SPACE} for r in r2[:a.mu]]

    log = []
    if a.reuse_parents:      # parents csv already scored on this same case set (e.g. a --gens 0 run)
        for r in r2[:a.mu]:
            row_ = {k: (float(v) if k != "stage" else "G0") for k, v in r.items() if v != ""}
            row_["n_unstable"] = int(float(r.get("n_unstable", 0) or 0))
            log.append(row_)
        print(f"gen 0: reusing {len(log)} scored parents from {a.parents}", flush=True)
        parents = []
    with Pool(a.workers) as pool:
        if parents:
            print(f"gen 0: re-scoring {len(parents)} round-2 leaders on {len(CASES)} harder cases", flush=True)
        for d, rs in zip(parents, evaluate(parents, pool) if parents else []):
            log.append(row("G0", d, rs))
            print(f"   parent: score {log[-1]['score']:.3f}  P(hard) {log[-1]['p_hard']:.2f}  "
                  f"unstable {log[-1]['n_unstable']}/{len(rs)}  [{time.time()-t0:.0f} s]", flush=True)
        sigmas = [float(x) for x in a.sigmas.split(",")][:a.gens]
        for g, sig in enumerate(sigmas, start=1):
            elite = sorted(log, key=lambda l: -l["score"])[:a.mu]
            kids = []
            while len(kids) < a.lam:
                par = to_unit({k: elite[len(kids) % len(elite)][k] for k in SPACE})
                child = from_unit({k: par[k] + rng.normal(0, sig) for k in SPACE})
                if feasible(child):
                    kids.append(child)
            for d, rs in zip(kids, evaluate(kids, pool)):
                log.append(row(f"G{g}", d, rs))
            b = max(log, key=lambda l: l["score"])
            nu = sum(l["n_unstable"] for l in log if l["stage"] == f"G{g}")
            print(f"gen {g} (sigma {sig}): best score {b['score']:.3f}  P(hard) {b['p_hard']:.2f}  unstable cases {nu}  "
                  f"slip {b['mean_slip_deg']:.2f} deg  peak {b['mean_peak_N']:.1f} N  [{time.time()-t0:.0f} s]", flush=True)

    log.sort(key=lambda l: -l["score"])
    best, start = log[0], max((l for l in log if l["stage"] == "G0"), key=lambda l: l["score"])
    with open(os.path.join(OUT, f"optimisation_{a.tag}.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(log[0]), extrasaction="ignore")
        w.writeheader()
        w.writerows(log)
    with open(os.path.join(OUT, f"optimisation_{a.tag}.json"), "w") as f:
        json.dump(dict(best=best, parents_best_on_hard_set=start, cases=len(CASES)), f, indent=2)
    for lab, rr in (("parent best ", start), (f"{a.tag} best    ", best)):
        print(f"{lab}: score {rr['score']:.3f}  P(soft) {rr['p_soft']:.2f}  P(hard) {rr['p_hard']:.2f}  "
              f"slip {rr['mean_slip_deg']:.2f} deg  peak {rr['mean_peak_N']:.1f} N")
    for k in SPACE:
        print(f"  {k:12s} {start[k]:10.4g} -> {best[k]:10.4g}")
    print(f"total {time.time()-t0:.0f} s")


if __name__ == "__main__":
    main()
