"""
Run GMAT scripts headless through the GMAT Python API (no GUI needed).

    python gmat\\run_gmat.py                                  # mission + both baselines
    python gmat\\run_gmat.py gmat\\DOCK200_Mission.script      # one script
    python gmat\\run_gmat.py --gmat C:\\GMAT                   # another GMAT install (default B:\\GMAT)

Outputs (hand-overs, rel-nav logs, contact windows, summaries, GmatLog) go to
gmat/output/, which the MuJoCo sims read by default.  Each script runs in its
own process and is checked for targeters that did not converge.

Needs the Python version GMAT's API was built for (R2022a: Python 3.9).
"""
import argparse
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output")
SCRIPTS = [os.path.join(HERE, "DOCK200_Mission.script"),
           os.path.join(HERE, "baselines", "IDSS_Baseline.script"),
           os.path.join(HERE, "baselines", "SPADEX_Baseline.script")]
SKIP_PLUGINS = ("libMatlabInterface", "libFminconOptimizer", "libOpenFramesInterface")


def startup_file(gmat):
    """API startup file with absolute paths, output to gmat/output (short path: SPICE limits path length)."""
    src = os.path.join(gmat, "bin", "gmat_startup_file.txt")
    dst = os.path.join(OUT, "api_startup_file.txt")
    root = gmat.replace("\\", "/").rstrip("/") + "/"
    lines = []
    for ln in open(src):
        if any(p in ln for p in SKIP_PLUGINS):
            continue
        ln = ln.replace("../plugins", root + "plugins")
        if ln.split("=")[0].strip() == "ROOT_PATH":
            ln = f"ROOT_PATH = {root}\n"
        elif ln.split("=")[0].strip() == "OUTPUT_PATH":
            ln = f"OUTPUT_PATH = {OUT.replace(chr(92), '/')}/\n"
        lines.append(ln)
    with open(dst, "w") as f:
        f.writelines(lines)
    return dst


def child(gmat, startup, script):
    sys.path.insert(0, os.path.join(gmat, "bin"))
    import gmatpy as gm
    gm.Setup(startup)
    log = os.path.join(OUT, "log_" + os.path.splitext(os.path.basename(script))[0] + ".txt")
    gm.UseLogFile(log)
    if not gm.LoadScript(script):
        print(f"LOAD FAILED (see {log})")
        sys.exit(2)
    sys.exit(0 if gm.RunScript() else 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scripts", nargs="*", default=SCRIPTS)
    ap.add_argument("--gmat", default=os.environ.get("GMAT_ROOT", r"B:\GMAT"))
    ap.add_argument("--child", help=argparse.SUPPRESS)
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if a.child:
        child(a.gmat, os.path.join(OUT, "api_startup_file.txt"), a.child)
    if not os.path.isfile(os.path.join(a.gmat, "bin", "gmatpy", "__init__.py")):
        sys.exit(f"GMAT Python API not found under {a.gmat}\\bin (use --gmat or set GMAT_ROOT)")
    startup_file(a.gmat)
    bad = 0
    for s in a.scripts:
        s = os.path.abspath(s)
        name = os.path.splitext(os.path.basename(s))[0]
        r = subprocess.run([sys.executable, os.path.abspath(__file__), "--gmat", a.gmat, "--child", s],
                           capture_output=True, text=True)
        log = os.path.join(OUT, f"log_{name}.txt")
        txt = open(log, errors="ignore").read() if os.path.isfile(log) else ""
        conv, fail = txt.count("The Targeter converged"), txt.count("did NOT converge")
        ok = r.returncode == 0 and fail == 0
        bad += not ok
        print(f"{name:24s} {'OK    ' if ok else 'FAILED'} targeters converged {conv}, not converged {fail}"
              f"{'' if r.returncode == 0 else f'  (exit {r.returncode})'}")
    print(f"outputs: {OUT}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
