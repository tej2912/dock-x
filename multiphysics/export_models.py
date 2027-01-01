"""
Export the MuJoCo models (MJCF) that the Genesis and Newton scripts load.

    python export_models.py            # -> multiphysics/models/{dock200,idss,spadex}.xml (+ *_engine.xml)

  <system>.xml         full MuJoCo model at the GMAT hand-over pose (same as the MuJoCo sims)
  <system>_engine.xml  the same model without the MuJoCo-only parts the shared controller
                       replaces (tendons, actuators, joint springs on the compliant axes)
"""
import os
import sys

from mission_core import scenario, strip_for_engine

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "models")


def export(system, handover="auto"):
    os.makedirs(OUT, exist_ok=True)
    sc = scenario(system, handover)
    p_full = os.path.join(OUT, f"{system}.xml")
    p_eng = os.path.join(OUT, f"{system}_engine.xml")
    with open(p_full, "w") as f:
        f.write(sc["xml"])
    with open(p_eng, "w") as f:
        f.write(strip_for_engine(sc["xml"]))
    return sc, p_full, p_eng


if __name__ == "__main__":
    for s in (sys.argv[1:] or ["dock200", "idss", "spadex"]):
        _, a, b = export(s)
        print("wrote", a, "and", os.path.basename(b))
