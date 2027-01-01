"""
Run the Dock X mission (CAD model) and the two baselines (IDSS, SPADEX)
headless, then tabulate and plot comparable capture metrics.

    python compare_baselines.py                            # GMAT hand-overs from gmat/output if present
    python compare_baselines.py --gmat-out B:\\GMAT\\output  # hand-overs from a GUI run of GMAT
    python compare_baselines.py --no-gmat                  # built-in start states
    python compare_baselines.py --include-gsat             # also the legacy GSAT-10 probe/drogue case

Writes output/comparison/baseline_comparison.{md,csv,png}
"""
import argparse
import csv
import os
import subprocess
import sys

import numpy as np

from gsat10_model import ModelParams
from peripheral_model import BASELINES

HERE = os.path.dirname(os.path.abspath(__file__))

ROOT = os.path.normpath(os.path.join(HERE, ".."))
CASES = [
    # key, label, script, extra args, handover file
    ("dock200", "Dock X mission (CAD model)", "dock200_mission_sim.py", [], "DOCK200_Handover.txt"),
    ("idss", "IDSS baseline (Dragon-class -> ISS)", "baseline_sim.py", ["--system", "idss"], "IDSS_Handover.txt"),
    ("spadex", "SPADEX baseline (SDX01 -> SDX02)", "baseline_sim.py", ["--system", "spadex"], "SPADEX_Handover.txt"),
]
GSAT_CASE = ("gsat10", "GSAT-10 servicer (probe/drogue, GEO)", "docking_sim.py", [], "GSAT10_Handover.txt")


def masses(key, handover=None):
    if key == "gsat10":
        p = ModelParams()
        return p.svc_dry + p.svc_prop + p.svc_xfer, p.cli_dry + p.cli_prop
    c = BASELINES[key]
    if key == "dock200":                       # dry masses include the CAD dock halves
        if handover:
            from docking_sim import read_handover
            h = read_handover(handover)
            if "svc_mass" in h:
                return h["svc_mass"], h["cli_mass"]
        return c.chs_dry + c.chs_prop + c.chs_xfer, c.tgt_mass + c.tgt_prop
    return (c.chs_dry + c.chs_prop + c.chs_xfer + c.mech.scs_mass,
            c.tgt_mass + c.tgt_port_mass + c.tgt_prop)


def load(path):
    with open(path) as f:
        r = csv.reader(f)
        hdr = next(r)
        data = np.array([[float(x) for x in row] for row in r])
    return {h: data[:, i] for i, h in enumerate(hdr)}


def metrics(key, L, handover=None):
    t = L["t"]
    fc = L["contact_N"]
    i0 = int(np.argmax(fc > 0)) if np.any(fc > 0) else None
    ic = int(np.argmax(L["latched"] > 0)) if np.any(L["latched"] > 0) else None
    m_c, m_t = masses(key, handover)
    m_red = m_c * m_t / (m_c + m_t)
    out = dict(chaser_kg=m_c, target_kg=m_t)
    if i0 is not None:
        v = L["rel_speed"][max(i0 - 2, 0)]
        out.update(t_first_contact=t[i0], v_contact_mm_s=v * 1e3, lat_mm=L["lat_true"][max(i0 - 2, 0)] * 1e3,
                   contact_energy_J=0.5 * m_red * v * v)
    if ic is not None:
        out.update(t_capture=t[ic], contact_to_capture_s=t[ic] - (t[i0] if i0 is not None else t[ic]))
    out["peak_force_N"] = float(fc.max())
    out["peak_force_per_tonne"] = out["peak_force_N"] / (m_c / 1000.0)
    out["rcs_prop_kg"] = float(L["svc_prop_kg"][0] - L["svc_prop_kg"].min())
    out["sim_time_s"] = float(t[-1])
    if "client_tank_kg" in L:
        out["xfer_kg"] = float(L["client_tank_kg"].max() - L["client_tank_kg"][0])
    elif "gsat10_tank_kg" in L:
        out["xfer_kg"] = float(L["gsat10_tank_kg"].max() - L["gsat10_tank_kg"][0])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gmat-out", default=os.path.join(ROOT, "gmat", "output"),
                    help="GMAT output folder holding the *_Handover.txt files (default: gmat/output)")
    ap.add_argument("--no-gmat", action="store_true", help="ignore GMAT hand-overs")
    ap.add_argument("--skip-run", action="store_true", help="only re-tabulate existing logs")
    ap.add_argument("--include-gsat", action="store_true", help="also run the GSAT-10 probe/drogue case")
    args = ap.parse_args()
    cases = CASES + ([GSAT_CASE] if args.include_gsat else [])
    outdir = os.path.join(HERE, "output", "comparison")
    os.makedirs(outdir, exist_ok=True)

    results, logs = {}, {}
    for key, label, script, extra, ho in cases:
        run_out = os.path.join(outdir, key)
        cmd = [sys.executable, os.path.join(HERE, script), "--out", run_out] + extra
        hpath = os.path.join(args.gmat_out, ho) if args.gmat_out else ""
        if not args.no_gmat and os.path.isfile(hpath):
            cmd += ["--handover", hpath]
        else:
            hpath = None
            cmd += ["--no-handover"] if key != "gsat10" else []
        if not args.skip_run:
            print(f"== running {label}")
            r = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            ok = "SUCCESS" in r.stdout
            print("   ", "SUCCESS" if ok else "FAILED")
        L = load(os.path.join(run_out, "docking_log.csv"))
        logs[key] = L
        results[key] = dict(label=label, handover="GMAT" if hpath else "built-in", **metrics(key, L, hpath))

    rows = [
        ("Start state", "handover", "{}"),
        ("Chaser mass [kg]", "chaser_kg", "{:,.0f}"),
        ("Target mass [kg]", "target_kg", "{:,.0f}"),
        ("Closing speed at contact [mm/s]", "v_contact_mm_s", "{:.1f}"),
        ("Lateral misalignment at contact [mm]", "lat_mm", "{:.1f}"),
        ("Contact energy (reduced mass) [J]", "contact_energy_J", "{:.3f}"),
        ("Peak interface force [N]", "peak_force_N", "{:.1f}"),
        ("Peak force per tonne of chaser [N/t]", "peak_force_per_tonne", "{:.1f}"),
        ("First contact -> capture [s]", "contact_to_capture_s", "{:.2f}"),
        ("Capture time from hand-over [s]", "t_capture", "{:.0f}"),
        ("RCS propellant, final approach [kg]", "rcs_prop_kg", "{:.3f}"),
        ("Propellant transferred [kg]", "xfer_kg", "{:.2f}"),
    ]
    keys = [c[0] for c in cases]
    md = ["| Metric | " + " | ".join(results[k]["label"] for k in keys) + " |",
          "|---|" + "---|" * len(keys)]
    for name, f, fmt in rows:
        md.append(f"| {name} | " + " | ".join(
            fmt.format(results[k][f]) if f in results[k] else "n/a" for k in keys) + " |")
    table = "\n".join(md)
    print("\n" + table)
    with open(os.path.join(outdir, "baseline_comparison.md"), "w") as f:
        f.write("# Docking baseline comparison (MuJoCo)\n\n" + table + "\n")
    with open(os.path.join(outdir, "baseline_comparison.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["metric"] + keys)
        for name, fld, _ in rows:
            w.writerow([name] + [results[k].get(fld, "") for k in keys])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    for k in keys:
        L, lab = logs[k], results[k]["label"]
        ax[0].semilogy(L["t"], np.maximum(L["s_true"], 1e-3), label=lab)
        t0 = results[k].get("t_first_contact", 0.0)
        sel = (L["t"] > t0 - 5) & (L["t"] < t0 + 40)
        ax[1].plot(L["t"][sel] - t0, L["contact_N"][sel] / (results[k]["chaser_kg"] / 1000), label=lab)
        ax[2].plot(L["t"], L["lat_true"] * 1e3, label=lab)
    ax[0].set(xlabel="t [s]", ylabel="axial range to port [m]", title="Final approach")
    ax[1].set(xlabel="t - first contact [s]", ylabel="contact force / chaser mass [N/t]", title="Capture loads")
    ax[2].set(xlabel="t [s]", ylabel="lateral misalignment [mm]", title="Alignment", yscale="log")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    fig.tight_layout()
    png = os.path.join(outdir, "baseline_comparison.png")
    fig.savefig(png, dpi=110)
    print(f"\nwrote {outdir}\\baseline_comparison.md / .csv / .png")


if __name__ == "__main__":
    main()
