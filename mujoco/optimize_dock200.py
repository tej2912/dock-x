"""
Simulation-driven optimisation of the Dock X capture mechanism.

Design variables (Mechanism fields): petal height / lean / span, and the
Soft-Capture-System compliance (lateral, tilt, axial stiffness + damping).
Round 2 adds the SPADEX-style slit petals + guide pins: V-entry width and
length, and how far in the pins reach (where they first meet the petals).
Every case is thrusters-off capture followed by a 5 s "stuck thruster"
disturbance (0.1 N m roll torque + 1 N lateral) after soft capture; hard
capture only counts if the roll error is inside the hook tolerance (1.5 deg).

    score = P(hard capture) + 0.25 P(soft only)
            - 0.15 mean(min(peak_force / 50 N, 2)) - 0.10 mean(t_hard / t_max)
            - 0.15 mean(min(roll_slip / 1.5 deg, 2))      (security)

Geometric constraints (from the CAD):
    * petal tips of the other half must stay >= 4 mm outside the central
      pedestal (r = 42 mm)  ->  petal_tip_inner_radius >= 46 mm
    * petal height <= 48 mm (depth available inside the housing)

    python optimize_dock200.py [--workers 22] [--n-lhs 48] [--n-local 24]
Writes output/dock200/optimisation.{csv,json,png}
"""
import argparse
import csv
import dataclasses
import itertools
import json
import math
import os
import time
from multiprocessing import Pool

import numpy as np

from peripheral_model import DOCK200, petal_tip_inner_radius, pin_tip_radius, max_slit_v

# name: (low, high, log-scale)
# round 2: compliance bounds narrowed around the round-1 optimum; slit variables added
SPACE = {
    "petal_h":     (0.034, 0.048, False),
    "petal_beta":  (8.0, 32.0, False),     # widened after round 2 hit 16
    "petal_span":  (40.0, 54.0, False),
    "k_lat":       (15.0, 90.0, True),
    "c_lat":       (7.0, 40.0, True),
    "k_tilt":      (0.3, 3.5, True),       # widened after round 2 hit ~0.66
    "c_tilt":      (0.2, 1.4, True),
    "kp_axial":    (70.0, 700.0, True),    # widened after round 2 hit 300
    "c_axial":     (60.0, 600.0, True),    # widened with kp_axial
    "slit_v":      (0.006, 0.036, False),
    "slit_v_frac": (0.2, 0.8, False),
    "pin_engage":  (0.4, 1.0, False),
}
CASES = list(itertools.product([0.0, 0.010, 0.020, 0.030],      # lateral offset [m]
                               [0.0, 2.5, 5.0],                 # tilt [deg]
                               [0.005, 0.012, 0.020]))          # closing speed [m/s]
T_MAX = 240.0
TIP_MIN = 0.046


def make_cfg(params):
    mech = dataclasses.replace(DOCK200.mech, **params)
    return dataclasses.replace(DOCK200, mech=mech)


def feasible(params):
    m = make_cfg(params).mech
    return (petal_tip_inner_radius(m) >= TIP_MIN and m.petal_h <= 0.048
            and m.slit_v <= max_slit_v(m)                    # fingers >= 4 mm at the tip
            and m.pin_engage >= 1.0 - m.slit_v_frac          # V entry covers the first pin contact
            and pin_tip_radius(m) >= 0.045)                  # pin clears the 42 mm pedestal by 3 mm


def baseline_params():
    return {k: getattr(DOCK200.mech, k) for k in SPACE}


def _worker(task):
    di, params, case = task
    from capture_envelope import run_case
    lat, tilt, v = case
    r = run_case("dock200", lat, tilt, v, t_max=T_MAX, cfg=make_cfg(params), disturb=True)
    return di, r


def score(results):
    hard = np.mean([r["hard"] for r in results])
    soft = np.mean([r["soft"] and not r["hard"] for r in results])
    peak = np.mean([min(r["peak_N"] / 50.0, 2.0) for r in results])
    tpen = np.mean([(r["t_hard"] / T_MAX) if r["hard"] else 1.0 for r in results])
    slips = [min(r["roll_slip_deg"] / 1.5, 2.0) for r in results if r["soft"]]
    slip = np.mean(slips) if slips else 2.0
    return hard + 0.25 * soft - 0.15 * peak - 0.10 * tpen - 0.15 * slip, hard, peak * 50.0


def row(stage, params, rs):
    s, h, pk = score(rs)
    slips = [r["roll_slip_deg"] for r in rs if r["soft"]]
    return dict(stage=stage, score=s, p_hard=h, mean_peak_N=pk,
                p_soft=float(np.mean([r["soft"] for r in rs])),
                mean_slip_deg=float(np.mean(slips)) if slips else float("nan"),
                n_unstable=int(sum(r.get("unstable", False) for r in rs)), **params)


def sample_lhs(n, rng):
    out = []
    u = np.array([rng.permutation(n) for _ in SPACE]).T + rng.random((n, len(SPACE)))
    u /= n
    for urow in u:
        p = {}
        for (k, (lo, hi, lg)), x in zip(SPACE.items(), urow):
            p[k] = math.exp(math.log(lo) + x * (math.log(hi) - math.log(lo))) if lg else lo + x * (hi - lo)
        out.append(p)
    return out


def perturb(p, rng, sigma=0.15):
    q = {}
    for k, (lo, hi, lg) in SPACE.items():
        if lg:
            v = p[k] * math.exp(rng.normal(0, sigma))
        else:
            v = p[k] + rng.normal(0, sigma * (hi - lo) / 2)
        q[k] = float(np.clip(v, lo, hi))
    return q


def evaluate(designs, pool):
    tasks = [(i, d, c) for i, d in enumerate(designs) for c in CASES]
    res = {i: [] for i in range(len(designs))}
    for di, r in pool.imap_unordered(_worker, tasks, chunksize=1):
        res[di].append(r)
    return [res[i] for i in range(len(designs))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--n-lhs", type=int, default=48)
    ap.add_argument("--n-local", type=int, default=24)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--quick", action="store_true", help="pipeline smoke test: 2 cases, tiny search")
    a = ap.parse_args()
    global CASES
    if a.quick:
        CASES = CASES[:2]
        a.n_lhs, a.n_local = 3, 2
    rng = np.random.default_rng(a.seed)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "output", "dock200")
    os.makedirs(out, exist_ok=True)
    t0 = time.time()

    designs = [baseline_params()]
    reference = dict(baseline_params(), slit=False)            # same design without slits/pins
    while len(designs) < a.n_lhs:
        for p in sample_lhs(a.n_lhs * 2, rng):
            if feasible(p) and len(designs) < a.n_lhs:
                designs.append(p)
    log = []
    with Pool(a.workers) as pool:
        print(f"stage A: {len(designs)} designs + plain reference x {len(CASES)} cases on {a.workers} workers", flush=True)
        allres = evaluate(designs + [reference], pool)
        ref_row = row("ref", {}, allres.pop())
        print(f"  plain-petal reference: score {ref_row['score']:.3f}  P(hard) {ref_row['p_hard']:.2f}  "
              f"slip {ref_row['mean_slip_deg']:.1f} deg", flush=True)
        for d, rs in zip(designs, allres):
            log.append(row("A", d, rs))
        with open(os.path.join(out, "optimisation_r2_stageA.json"), "w") as f:     # checkpoint
            json.dump(dict(log=log, ref=ref_row), f)
        print(f"  baseline score {log[0]['score']:.3f} (hard {log[0]['p_hard']:.2f}); "
              f"best {max(l['score'] for l in log):.3f}  [{time.time()-t0:.0f} s]", flush=True)

        top = sorted(log, key=lambda l: -l["score"])[:4]
        local = []
        per = max(1, a.n_local // len(top))
        for t in top:
            base = {k: t[k] for k in SPACE}
            n = 0
            while n < per:
                q = perturb(base, rng)
                if feasible(q):
                    local.append(q)
                    n += 1
        print(f"stage B: {len(local)} local designs", flush=True)
        for d, rs in zip(local, evaluate(local, pool)):
            log.append(row("B", d, rs))

    log.sort(key=lambda l: -l["score"])
    best = log[0]
    base = [l for l in log if l["stage"] == "A"][0] if False else None
    base_row = next(l for l in log if all(abs(l[k] - baseline_params()[k]) < 1e-12 for k in SPACE))
    with open(os.path.join(out, "optimisation_r2.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(log[0]), extrasaction="ignore")
        w.writeheader()
        w.writerows(log)
    with open(os.path.join(out, "optimisation_r2.json"), "w") as f:
        json.dump(dict(best=best, baseline=base_row, plain_reference=ref_row, cases=len(CASES), t_max=T_MAX), f, indent=2)
    for lab, rr in (("plain ref", ref_row), ("baseline ", base_row), ("optimised", best)):
        print(f"{lab}: score {rr['score']:.3f}  P(soft) {rr['p_soft']:.2f}  P(hard) {rr['p_hard']:.2f}  "
              f"slip {rr['mean_slip_deg']:.2f} deg  mean peak {rr['mean_peak_N']:.1f} N")
    for k in SPACE:
        print(f"  {k:11s} {base_row[k]:10.4g} -> {best[k]:10.4g}")
    print(f"total {time.time()-t0:.0f} s")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    A = [l for l in log if l["stage"] == "A"]
    B = [l for l in log if l["stage"] == "B"]
    for grp, mk, lab in ((A, "o", "space-filling"), (B, "^", "local refine")):
        ax[0].scatter([l["mean_peak_N"] for l in grp], [l["p_hard"] for l in grp], marker=mk, label=lab, alpha=0.7)
        ax[1].scatter([l["slit_v"] * 1e3 for l in grp], [l["pin_engage"] for l in grp],
                      c=[l["score"] for l in grp], marker=mk, cmap="viridis")
        ax[2].scatter([l["k_tilt"] for l in grp], [l["k_lat"] for l in grp],
                      c=[l["score"] for l in grp], marker=mk, cmap="viridis")
    for axi, rr_, lab in ((ax[0], base_row, "baseline"), (ax[0], best, "optimised")):
        axi.scatter([rr_["mean_peak_N"]], [rr_["p_hard"]], s=160, facecolors="none",
                    edgecolors="r" if lab == "optimised" else "k", linewidths=2, label=lab)
    ax[0].set(xlabel="mean peak force [N]", ylabel="P(hard capture)", title="Capture vs loads")
    ax[1].set(xlabel="slit V-entry width [mm]", ylabel="pin engage (fraction of petal height)", title="Slit / pin geometry (colour = score)")
    ax[2].set(xlabel="tilt stiffness [N m/rad]", ylabel="lateral stiffness [N/m]", xscale="log", yscale="log",
              title="SCS compliance (colour = score)")
    ax[0].legend(fontsize=8)
    for axi in ax:
        axi.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "optimisation_r2.png"), dpi=110)


if __name__ == "__main__":
    main()
