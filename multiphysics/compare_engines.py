"""
Cross-check the same docking mission in MuJoCo, Genesis and Newton.

    ..\\.venv-gpu\\Scripts\\python compare_engines.py                    # tabulate existing runs (dock200)
    ..\\.venv-gpu\\Scripts\\python compare_engines.py --run              # (re)run Genesis + Newton first
    ..\\.venv-gpu\\Scripts\\python compare_engines.py --system spadex --run

MuJoCo results are read from mujoco/output/comparison/<system>/ (written by
mujoco/compare_baselines.py or run_all.py). Writes output/engine_comparison_<system>.{md,png}
"""
import argparse
import csv
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))


def runs(system):
    return {"MuJoCo": os.path.join(ROOT, "mujoco", "output", "comparison", system),
            "Genesis": os.path.join(HERE, "output", "genesis", system),
            "Newton": os.path.join(HERE, "output", "newton", system)}


def load(d):
    p = os.path.join(d, "docking_log.csv")
    if not os.path.isfile(p):
        return None, ""
    with open(p) as f:
        r = csv.reader(f)
        hdr = next(r)
        rows = [[float(x) for x in row[:len(hdr)]] for row in r]
    L = {h: np.array([row[i] for row in rows]) for i, h in enumerate(hdr) if i < len(rows[0])}
    ev = open(os.path.join(d, "docking_events.txt")).read() if os.path.isfile(os.path.join(d, "docking_events.txt")) else ""
    return L, ev


def metrics(L, ev):
    out = {}
    m = re.search(r"t=\s*([\d.]+)s.*first contact: v_close=([-\d.]+) mm/s\s+lat=([\d.]+) mm\s+ang=([\d.]+) deg", ev)
    if m:
        out.update(t_contact=float(m.group(1)), v_close=float(m.group(2)), lat=float(m.group(3)), ang=float(m.group(4)))
    m = re.search(r"t=\s*([\d.]+)s.*-> SOFT_CAPTURE \(latches closed: lateral ([\d.]+) mm", ev)
    if m:
        out.update(t_soft=float(m.group(1)), latch_lat=float(m.group(2)))
    m = re.search(r"t=\s*([\d.]+)s.*-> HARD_CAPTURE", ev)
    if m:
        out["t_hard"] = float(m.group(1))
    m = re.search(r"t=\s*([\d.]+)s.*-> DONE", ev)
    if m:
        out["t_done"] = float(m.group(1))
    out["peak_N"] = float(L["contact_N"].max())
    out["xfer_kg"] = float(L["client_tank_kg"].max() - L["client_tank_kg"][0])
    out["rcs_kg"] = float(L["svc_prop_kg"][0] - L["svc_prop_kg"].min())
    out["retries"] = ev.count("no capture, attempt")
    out["result"] = "SUCCESS" if ("t_hard" in out and "t_done" in out) else "FAILED"
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--system", choices=["dock200", "idss", "spadex"], default="dock200")
    ap.add_argument("--run", action="store_true", help="run Genesis and Newton before tabulating")
    a = ap.parse_args()
    if a.run:
        for script in ("genesis_dock200.py", "newton_dock200.py"):
            print(f"== running {script} --system {a.system}", flush=True)
            subprocess.run([sys.executable, os.path.join(HERE, script), "--system", a.system], cwd=HERE)
    res, logs = {}, {}
    for eng, d in runs(a.system).items():
        L, ev = load(d)
        if L is None:
            print(f"   {eng}: no run found in {d}")
            continue
        logs[eng], res[eng] = L, metrics(L, ev)
    rows = [("Result", "result", "{}"), ("First contact [s]", "t_contact", "{:.1f}"),
            ("Closing speed at contact [mm/s]", "v_close", "{:.1f}"), ("Lateral offset at contact [mm]", "lat", "{:.1f}"),
            ("Latches close, lateral [mm]", "latch_lat", "{:.1f}"), ("Soft capture [s]", "t_soft", "{:.1f}"),
            ("Hard capture [s]", "t_hard", "{:.1f}"), ("Peak ring contact force [N]", "peak_N", "{:.1f}"),
            ("Capture retries", "retries", "{}"), ("Propellant transferred [kg]", "xfer_kg", "{:.2f}"),
            ("RCS propellant used [kg]", "rcs_kg", "{:.3f}"), ("Back at stand-off [s]", "t_done", "{:.0f}")]
    eng = list(res)
    md = ["| Metric | " + " | ".join(eng) + " |", "|---|" + "---|" * len(eng)]
    for name, k, fmt in rows:
        md.append(f"| {name} | " + " | ".join(fmt.format(res[e][k]) if k in res[e] else "n/a" for e in eng) + " |")
    table = "\n".join(md)
    print("\n" + table)
    os.makedirs(os.path.join(HERE, "output"), exist_ok=True)
    with open(os.path.join(HERE, "output", f"engine_comparison_{a.system}.md"), "w") as f:
        f.write(f"# {a.system}: same mission in MuJoCo, Genesis and Newton\n\n" + table + "\n")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6))
    for e, L in logs.items():
        ax[0].semilogy(L["t"], np.maximum(L["s_true"], 1e-3), label=e)
        t0 = res[e].get("t_contact", 0.0)
        sel = (L["t"] > t0 - 3) & (L["t"] < t0 + 30)
        ax[1].plot(L["t"][sel] - t0, L["contact_N"][sel], label=e)
        ax[2].plot(L["t"], L["stroke"] * 1e3, label=e)
    ax[0].set(xlabel="t [s]", ylabel="ring-to-port axial range [m]", title="Approach")
    ax[1].set(xlabel="t - first contact [s]", ylabel="ring contact force [N]", title="Capture loads")
    ax[2].set(xlabel="t [s]", ylabel="Stewart ring extension [mm]", title="Soft-capture ring")
    for x in ax:
        x.grid(alpha=0.3)
        x.legend()
    fig.suptitle(f"{a.system}: MuJoCo vs Genesis vs Newton (same model, controller and GMAT hand-over)")
    fig.tight_layout()
    p = os.path.join(HERE, "output", f"engine_comparison_{a.system}.png")
    fig.savefig(p, dpi=110)
    print("wrote", p)


if __name__ == "__main__":
    main()
