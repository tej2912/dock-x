"""
Single source of truth for the Dock X design parameters.

    design/dock200_design.json   <- written here, read by the CAD and
                                    mujoco/peripheral_model.py at import time

    python design/apply_design.py --from mujoco/output/dock200/optimisation_r3.json
    python design/apply_design.py --show

Units in the JSON: millimetres, degrees, N/m, N s/m, N m/rad.
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "dock200_design.json")

# optimiser key -> (json key, scale from optimiser units to json units)
MAP = {
    "petal_h": ("petal_h_mm", 1000.0), "petal_beta": ("petal_lean_deg", 1.0),
    "petal_span": ("petal_span_deg", 1.0), "slit_v": ("slit_v_mm", 1000.0),
    "slit_v_frac": ("slit_v_frac", 1.0), "pin_engage": ("pin_engage", 1.0),
    "k_lat": ("scs_k_lat_N_per_m", 1.0), "c_lat": ("scs_c_lat_Ns_per_m", 1.0),
    "k_tilt": ("scs_k_tilt_Nm_per_rad", 1.0), "c_tilt": ("scs_c_tilt_Nms_per_rad", 1.0),
    "kp_axial": ("scs_kp_axial_N_per_m", 1.0), "c_axial": ("scs_c_axial_Ns_per_m", 1.0),
}


def load():
    with open(PATH) as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="src", help="optimiser result json (uses its 'best' entry)")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args()
    if a.src:
        with open(a.src) as f:
            res = json.load(f)
        best = res["best"]
        d = {"source": os.path.relpath(a.src, os.path.dirname(HERE)).replace("\\", "/"),
             "score": round(best["score"], 4), "p_hard": round(best["p_hard"], 3),
             "mean_slip_deg": round(best["mean_slip_deg"], 3), "mean_peak_N": round(best["mean_peak_N"], 2)}
        for k, (jk, sc) in MAP.items():
            d[jk] = round(float(best[k]) * sc, 4)
        # fixed (not optimised) design values, kept here so every consumer agrees
        d.update(pin_dia_mm=4.0, slit_clear_mm=1.0, detent_w_mm=3.8, latches=6, hooks=6,
                 hook_roll_tol_deg=1.5, latch_lateral_tol_mm=10.0, latch_tilt_tol_deg=2.0)
        with open(PATH, "w") as f:
            json.dump(d, f, indent=2)
        print("wrote", PATH)
    print(json.dumps(load(), indent=2))


if __name__ == "__main__":
    main()
