"""Write fea/FEA_Results.md from results/summary.json."""
import json, os

HERE = os.path.dirname(os.path.abspath(__file__))
S = json.load(open(os.path.join(HERE, "results", "summary.json")))
ORDER = ["S1_petal_tip", "S2_pin_shear", "S3_slot_bearing", "S4_hook_preload", "S5_striker_preload",
         "S6_structure_preload", "S7_ring_pushoff", "S8_latch_hold", "S9_launch_axial", "S10_launch_lateral"]
MARGIN = 2.0

L = []
L.append("# Dock X: linear static FEA (SOLIDWORKS Simulation)\n")
L.append("Ten load cases, each a linear static study in SOLIDWORKS Simulation 2027 (solid mesh, high-quality "
         "quadratic tetrahedra, FFEPlus/automatic solver). The studies live in copies of the parts in "
         "`fea/models/*_FEA.SLDPRT` (the CAD originals are untouched) and are rebuilt by `fea/run_studies.py`.\n")
L.append("This is a first-pass check: linear elastic, small displacement, rigid fixtures, loads that do not move. "
         "Contact, bolt preload, fatigue, vibration and buckling are not modelled.\n")
L.append("## Results\n")
L.append("| Case | Part (material) | Load | Peak von Mises (MPa) | Yield (MPa) | FoS | Max displacement (mm) | Mesh (nodes) |")
L.append("|---|---|---|---|---|---|---|---|")
for k in ORDER:
    r = S.get(k)
    if r is None:
        continue
    if "error" in r:
        L.append(f"| {k} | | | failed: {r['error']} | | | | |")
        continue
    mat = r["material"].replace("Solution treated and aged", " STA")
    flag = "" if r["fos"] >= MARGIN else " ⚠"
    L.append(f"| **{k.split('_', 1)[0]}** {r['title']} | {r['part'].replace('DOCK200_', '')} ({mat}) | {r['load']} | "
             f"{r['max_von_mises_MPa']:.1f} | {r['yield_MPa']:.0f} | **{r['fos']:.1f}**{flag} | "
             f"{r['max_displacement_mm']:.4f} | {r['mesh_size_mm']} mm ({r['nodes']:,}) |")
L.append("")
L.append("FoS = yield / peak nodal von Mises. Because the model is linear, the load that would just reach yield is "
         "FoS × the applied load.\n")
L.append("## Load cases and assumptions\n")
for k in ORDER:
    r = S.get(k)
    if r and "error" not in r:
        L.append(f"- **{k}**: {r['title']}. Fixed: {r['fixture']}. Load: {r['load']}.")
L.append("")
L.append("- **Contact loads (S1, S2, S3, S8):** 71.1 N, the worst single contact peak in the 72-case validation "
         "(plain petals). It is applied to one feature at a time. The final design's CAD-model maximum is 22.8 N, "
         "so the real margin is about 3× higher than shown.")
L.append("- **Hook preload (S4, S5, S6):** 100 N per hook (600 N total) is an **assumed** value. It is sized to "
         "compress the face seal (groove r 92–94 mm, about 584 mm long) and seat the pogo pins. The design files "
         "do not yet define it.")
L.append("- **Push-off (S7):** 300 N, the six leg load cells at their 50 N rating. The simulated undock push-off "
         "is only 12.7 N.")
L.append("- **Launch (S9, S10):** **assumed** 20 g quasi-static, applied once axially and once laterally. It acts on "
         "the structure's own mass plus the 0.97 kg it carries (pedestal, avionics, fluid bay, legs, ring), applied "
         "as a load on the web.")
L.append("- **Materials** come from the SOLIDWORKS library:\n"
         "  - 7075-T6: yield 505 MPa\n"
         "  - 6061-T6: yield 275 MPa\n"
         "  - Ti-6Al-4V STA: yield 827 MPa\n"
         "  - The guide pins are modelled as part of the 7075 ring. The design calls for hardened steel, so the "
         "pin result is conservative.")
L.append("- **Peaks at fixtures and sharp inside corners** are partly mesh singularities. The stress a little "
         "away from them is lower.\n")
L.append("## Plots\n")
L.append("Plots show the deformed shape at true scale (1:1, \"Deformation scale: 1\" on each plot); at these loads the deformation is too small to see, so read the colours, not the shape.\n")
for k in ORDER:
    r = S.get(k)
    if r and "error" not in r:
        L.append(f"### {k}: {r['title']}\n")
        L.append(f"![{k} stress](results/{k}_stress.png)\n")
open(os.path.join(HERE, "FEA_Results.md"), "w", encoding="utf-8").write("\n".join(L))
print("written")
