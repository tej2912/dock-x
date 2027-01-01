"""
BASELINES - IDSS and SPADEX docking in MuJoCo (for comparison with the Dock X mission).

    python baseline_sim.py --system idss                 # GMAT hand-over from gmat/output if present
    python baseline_sim.py --system spadex --viewer --speed 20
    python baseline_sim.py --system all --plot           # both, one after the other
    python baseline_sim.py --system idss --handover B:\\GMAT\\output\\IDSS_Handover.txt

Chain:  gmat/baselines/IDSS_Baseline.script   -> IDSS_Handover.txt   (20 m, +V-bar)
        gmat/baselines/SPADEX_Baseline.script -> SPADEX_Handover.txt (15 m, -V-bar)
        -> this sim -> output/baselines/<system>/

Models: androgynous peripheral docks (capture ring + 3 petals, 6-DOF compliant
soft-capture ring, latches, hooks) sized from public IDSS / SPADEX information
(peripheral_model.py).  Same GNC, rel-nav filter, Clohessy-Wiltshire dynamics and
state machine as the Dock X mission sim, so the results compare like for like.
"""
import argparse
import os
import sys

from peripheral_docking_sim import PeripheralDockingSim

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
HANDOVER = {"idss": "IDSS_Handover.txt", "spadex": "SPADEX_Handover.txt"}


def run_one(system, a):
    a = argparse.Namespace(**vars(a))
    a.system = system
    if a.no_handover:
        a.handover = None
    elif a.handover is None:
        p = os.path.join(ROOT, "gmat", "output", HANDOVER[system])
        a.handover = p if os.path.isfile(p) else None
    if a.handover is None:
        print(f"[handover] none - {system} starts from its built-in state")
    out = a.out or os.path.join(HERE, "output", "baselines", system)
    sim = PeripheralDockingSim(a)
    ok = sim.run()
    sim.save(out)
    if a.plot:
        sim.plot(out)
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--system", choices=["idss", "spadex", "all"], required=True)
    ap.add_argument("--handover", help="GMAT hand-over file (default: gmat/output/<SYSTEM>_Handover.txt)")
    ap.add_argument("--no-handover", action="store_true")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--max-time", type=float, default=4000.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    systems = ["idss", "spadex"] if a.system == "all" else [a.system]
    if len(systems) > 1 and (a.handover or a.out):
        sys.exit("--handover / --out need a single --system")
    ok = all([run_one(s, a) for s in systems])
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
