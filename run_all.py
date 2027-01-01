"""
End-to-end: GMAT (mission + baselines) -> MuJoCo (mission on the CAD model + baselines) -> comparison.

    python run_all.py                  # GMAT headless (Python API) + all MuJoCo runs
    python run_all.py --skip-gmat      # reuse gmat/output (e.g. after running the scripts in the GMAT GUI
                                       #   and copying the *_Handover.txt files there)
    python run_all.py --video          # also render the mission MP4
    python run_all.py --gmat C:\\GMAT   # GMAT install (default B:\\GMAT or %GMAT_ROOT%)

GMAT outputs: gmat/output/   MuJoCo outputs: mujoco/output/{mission,comparison}/
"""
import argparse
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
MJ = os.path.join(ROOT, "mujoco")


def run(label, cmd, cwd):
    print(f"\n=== {label}\n    {' '.join(cmd)}", flush=True)
    r = subprocess.run(cmd, cwd=cwd)
    print(f"    -> {'OK' if r.returncode == 0 else 'FAILED (exit %d)' % r.returncode}", flush=True)
    return r.returncode == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--skip-gmat", action="store_true")
    ap.add_argument("--gmat", default=os.environ.get("GMAT_ROOT", r"B:\GMAT"))
    ap.add_argument("--video", action="store_true")
    a = ap.parse_args()
    py = sys.executable
    ok = True
    if not a.skip_gmat:
        ok &= run("GMAT: Dock X mission + IDSS + SPADEX baselines",
                  [py, os.path.join(ROOT, "gmat", "run_gmat.py"), "--gmat", a.gmat], ROOT)
    ok &= run("GMAT graphs (gmat/output/*_mission_graphs.png)", [py, os.path.join(ROOT, "gmat", "plot_gmat.py")], ROOT)
    ok &= run("MuJoCo: Dock X mission (CAD model) + baselines, comparison table",
              [py, "compare_baselines.py"], MJ)
    if a.video:
        ok &= run("MuJoCo: mission video", [py, "dock200_mission_sim.py", "--video", "--plot"], MJ)
    print("\nALL OK" if ok else "\nSOME STEPS FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
