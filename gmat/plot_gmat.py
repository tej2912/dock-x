"""
Mission graphs from the GMAT reports (run the scripts first: python gmat\\run_gmat.py,
or copy the GUI's output files into gmat\\output).

    python gmat\\plot_gmat.py                 # Dock X mission + both baselines
    python gmat\\plot_gmat.py dock200         # one scenario
    python gmat\\plot_gmat.py --out C:\\GMAT\\output   (read/write another folder)

Per scenario, gmat/output/<NAME>_mission_graphs.png:
  1 range to target (log) with the hold points        6 relative speed (log)
  2 approach trajectory, R-bar vs V-bar [km]          7 propellant in every tank
  3 close range, last 5 km [m]                        8 delta-v per manoeuvre (from the tank drops)
  4 out-of-plane offset (plane match)                 9 ground-station contact windows
  5 altitudes of both spacecraft
"""
import argparse
import glob
import os
import re
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
G0 = 9.80665
SCEN = {
    "dock200": dict(prefix="DOCK200", title="Dock X mission: servicer -> client (500 km SSO)", chaser="Servicer",
                    target="Client", isp=220.0, dry=150.0, holds_km=[5, 1, 0.25, 0.05, 0.01],
                    mass_cols=["Servicer.SvcPropTank.FuelMass", "Servicer.SvcXferTank.FuelMass"]),
    "idss": dict(prefix="IDSS", title="IDSS baseline: Dragon-class -> ISS", chaser="Dragon", target="ISS", isp=300.0,
                 dry=9800.0, holds_km=[1.5, 0.4, 0.22, 0.02], mass_cols=["Dragon.DragonProp.FuelMass"]),
    "spadex": dict(prefix="SPADEX", title="SPADEX baseline: SDX01 -> SDX02", chaser="SDX01", target="SDX02", isp=220.0,
                   dry=195.0, holds_km=[20, 5, 1.5, 0.5, 0.225, 0.015], mass_cols=["SDX01.SDX01Tank.FuelMass"]),
}


def read_report(path):
    with open(path) as f:
        hdr = f.readline().split()
        rows = []
        for ln in f:
            try:
                rows.append([float(x) for x in ln.split()])
            except ValueError:
                pass
    rows = [r for r in rows if len(r) == len(hdr)]
    # The report is written on every targeter pass (SolverIterations = Current). When time jumps
    # back, a new pass has started from that epoch: drop the rows it replaces. What remains is
    # the last (converged) pass of every targeter = the trajectory actually flown.
    flown = []
    for r in rows:
        while flown and flown[-1][0] > r[0] + 1e-12:
            flown.pop()
        flown.append(r)
    a = np.array(flown)
    return {h: a[:, i] for i, h in enumerate(hdr)}


def col(d, suffix):
    for k in d:
        if k.endswith(suffix):
            return d[k]
    return None


def read_contacts(folder, prefix):
    """{(target, station): [(start, stop) datetimes]} from every <prefix>_*Contacts.txt"""
    out = {}
    for p in glob.glob(os.path.join(folder, f"{prefix}_*Contacts.txt")):
        target = station = None
        for ln in open(p):
            m = re.match(r"Target:\s*(\S+)", ln)
            if m:
                target = m.group(1)
            m = re.match(r"Observer:\s*(\S+)", ln)
            if m:
                station = m.group(1)
            m = re.match(r"(\d\d \w\w\w \d{4} [\d:.]+)\s+(\d\d \w\w\w \d{4} [\d:.]+)\s+([\d.]+)", ln)
            if m and target and station:
                f = lambda s: datetime.strptime(s[:20], "%d %b %Y %H:%M:%S")
                out.setdefault((target, station), []).append((f(m.group(1)), f(m.group(2))))
    return out


def manoeuvres(t_h, prop, m_total, isp, gap_h=0.05, min_kg=1e-5):
    """Burns = drops of the PROPULSION tank (not the propellant handed to the client);
    delta-v from the rocket equation on the whole spacecraft mass -> [(t_h, dv m/s)]"""
    dm = -np.diff(prop)
    idx = np.where(dm > min_kg)[0]
    burns, cur = [], None
    for i in idx:
        if cur and t_h[i] - cur[0] < gap_h:
            cur[2] += dm[i]
        else:
            if cur:
                burns.append(cur)
            cur = [t_h[i], m_total[i], dm[i]]
    if cur:
        burns.append(cur)
    return [(t, isp * G0 * np.log(m0 / (m0 - used))) for t, m0, used in burns]


def plot(name, folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sc = SCEN[name]
    p = os.path.join(folder, f"{sc['prefix']}_RelNav.txt")
    if not os.path.isfile(p):
        print(f"{name}: {p} not found - run the GMAT script first")
        return None
    d = read_report(p)
    mjd = col(d, "UTCModJulian")
    t = (mjd - mjd[0]) * 24.0
    X, Y, Z = (col(d, f"LVLH.{c}") for c in "XYZ")
    VX, VY, VZ = (col(d, f"LVLH.V{c}") for c in "XYZ")
    rng = np.sqrt(X ** 2 + Y ** 2 + Z ** 2)
    spd = np.sqrt(VX ** 2 + VY ** 2 + VZ ** 2) * 1e3
    # docked = co-located AFTER the vehicles have been apart (SPADEX starts co-located at injection)
    apart = np.where(rng > 1e-3)[0]
    after = np.arange(len(t)) > (apart[0] if len(apart) else 0)
    docked = (rng < 1e-6) & after
    i_dock = int(np.argmax(docked)) if docked.any() else len(t)
    pre = np.arange(len(t)) < i_dock
    alt_c, alt_t = d[f"{sc['chaser']}.Earth.Altitude"], d[f"{sc['target']}.Earth.Altitude"]
    tanks = {k: d[k] for k in d if k.endswith("FuelMass")}
    m_total = sc["dry"] + sum(d[k] for k in sc["mass_cols"] if k in d) if all(k in d for k in sc["mass_cols"]) \
        else col(d, "TotalMass")

    fig = plt.figure(figsize=(19, 14))
    gs = fig.add_gridspec(3, 3, hspace=0.33, wspace=0.25)
    ax = [fig.add_subplot(gs[i // 3, i % 3]) for i in range(9)]

    # 1 range
    a = ax[0]
    a.semilogy(t[pre], np.maximum(rng[pre], 1e-4), color="C0")
    for h in sc["holds_km"]:
        a.axhline(h, ls=":", lw=0.8, color="gray")
        a.text(t[0], h * 1.08, f"{h*1e3:.0f} m" if h < 1 else f"{h:g} km", fontsize=8, color="gray")
    if docked.any():
        a.axvspan(t[i_dock], t[docked][-1], color="green", alpha=0.15, label="docked (contact physics in MuJoCo)")
        a.legend(fontsize=8, loc="upper right")
    a.set(xlabel="mission elapsed time [h]", ylabel="range to target [km]", title="Range to target")

    # 2 approach trajectory (from <120 km)
    a = ax[1]
    sel = pre & (rng < 120)
    a.plot(Y[sel], X[sel], color="C1")
    a.plot(0, 0, "k*", ms=12, label=sc["target"])
    a.set(xlabel="V-bar (along-track) [km]", ylabel="R-bar (radial, up) [km]", title="Approach trajectory (LVLH)")
    a.legend(fontsize=8)

    # 3 close range in metres
    a = ax[2]
    sel = pre & (rng < 6)
    a.plot(Y[sel] * 1e3, X[sel] * 1e3, color="C2")
    side = np.sign(np.median(Y[sel])) if sel.any() else -1.0
    for h in sc["holds_km"]:
        if h < 6:
            a.plot(side * h * 1e3, 0, "o", color="gray", ms=5)
    a.plot(0, 0, "k*", ms=12)
    a.set(xlabel="V-bar [m]", ylabel="R-bar [m]", title="Close range: last 5 km (hold points as dots)")

    # 4 out-of-plane
    a = ax[3]
    a.plot(t[pre], Z[pre] * 1e3, color="C3")
    a.set(xlabel="mission elapsed time [h]", ylabel="H-bar (out of plane) [m]", title="Out-of-plane offset / plane match")

    # 5 altitudes
    a = ax[4]
    a.plot(t, alt_c, label=sc["chaser"])
    a.plot(t, alt_t, label=sc["target"], ls="--")
    a.set(xlabel="mission elapsed time [h]", ylabel="altitude [km]", title="Altitudes")
    a.legend(fontsize=8)

    # 6 relative speed
    a = ax[5]
    a.semilogy(t[pre], np.maximum(spd[pre], 1e-5), color="C4")
    a.set(xlabel="mission elapsed time [h]", ylabel="relative speed [m/s]", title="Relative speed (drops = braking burns)")

    # 7 tanks
    a = ax[6]
    for k, v in tanks.items():
        a.plot(t, v, label=k.split(".")[-2] if k.count(".") > 1 else k)
    a.set(xlabel="mission elapsed time [h]", ylabel="propellant [kg]", title="Propellant in every tank")
    a.legend(fontsize=8)

    # 8 delta-v per manoeuvre
    a = ax[7]
    prop = d.get(sc["mass_cols"][0])
    burns = manoeuvres(t, prop, m_total, sc["isp"]) if (m_total is not None and prop is not None) else []
    if burns:
        bt, bdv = zip(*burns)
        a.bar(range(len(bdv)), bdv, color="C5")
        a.set_xticks(range(len(bdv)), [f"{x:.1f} h" for x in bt], rotation=60, fontsize=7)
        a.set_title(f"Delta-v per manoeuvre (total {sum(bdv):.1f} m/s, {prop[0]-prop.min():.2f} kg)")
    a.set(ylabel="delta-v [m/s]")

    # 9 contact windows
    a = ax[8]
    cts = read_contacts(folder, sc["prefix"])
    t0 = datetime.strptime("17 Nov 1858", "%d %b %Y")
    keys = sorted(cts)
    epoch_mjd = mjd[0]
    for i, k in enumerate(keys):
        for s0, s1 in cts[k]:
            h0 = ((s0 - t0).total_seconds() / 86400.0 - epoch_mjd - 29999.5) * 24.0
            h1 = ((s1 - t0).total_seconds() / 86400.0 - epoch_mjd - 29999.5) * 24.0
            a.barh(i, h1 - h0, left=h0, height=0.6, color="C0" if k[0] == sc["chaser"] else "C1")
    a.set_yticks(range(len(keys)), [f"{k[0]} - {k[1]}" for k in keys], fontsize=7)
    a.set(xlabel="mission elapsed time [h]", title="Ground-station contact windows")
    a.set_xlim(0, t[-1])

    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(sc["title"] + f"   (GMAT, {t[-1]:.1f} h)", fontsize=15)
    out = os.path.join(folder, f"{sc['prefix']}_mission_graphs.png")
    fig.savefig(out, dpi=100, bbox_inches="tight")
    plt.close(fig)
    print(f"{name}: {out}   ({len(burns)} manoeuvres, {sum(b[1] for b in burns):.1f} m/s)")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenarios", nargs="*", help="dock200 / idss / spadex (default: all)")
    ap.add_argument("--out", default=os.path.join(HERE, "output"), help="folder with the GMAT reports")
    a = ap.parse_args()
    for s in a.scenarios or list(SCEN):
        plot(s, a.out)


if __name__ == "__main__":
    main()
