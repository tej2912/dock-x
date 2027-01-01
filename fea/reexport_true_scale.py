"""Re-save every study's stress and displacement pictures with the deformed shape at
true scale (1:1) instead of SOLIDWORKS' automatic exaggeration. No re-solve: the results
already stored with each *_FEA.SLDPRT are reused."""
import os, sys
from run_studies import *  # STUDIES, MODELS, OUT, set_true_scale, call0, ...


def main(keys):
    app, cw = app_and_cw()
    by_part = {}
    for s in STUDIES:
        if not keys or s["key"] in keys:
            by_part.setdefault(s["part"], []).append(s["key"])
    for part, study_keys in by_part.items():
        path = os.path.join(MODELS, part + "_FEA.SLDPRT")
        doc = app.OpenDoc6(path, 1, 0, "", byref_i4(), byref_i4())
        app.ActivateDoc3(doc.GetTitle, False, 0, byref_i4())
        sm = cw.ActiveDoc.StudyManager
        names = [sm.GetStudy(i).Name for i in range(sm.StudyCount)]
        for key in study_keys:
            if key not in names:
                print(f"{key}: no study in {part}"); continue
            sm.ActiveStudy = names.index(key)
            res = sm.GetStudy(names.index(key)).Results
            if res is None:
                print(f"{key}: no results"); continue
            for plot, tag in (("Stress1", "stress"), ("Displacement1", "displacement")):
                try:
                    r = set_true_scale(res, plot)
                    res.ActivatePlot(plot)
                    doc.ShowNamedView2("*Isometric", 7)
                    call0(doc, "ViewZoomtofit2")
                    png = os.path.join(OUT, f"{key}_{tag}.png")
                    doc.Extension.SaveAs3(png, 0, 1, NOTHING, NOTHING, byref_i4(), byref_i4())
                    print(f"{key} {tag}: true scale ({r}) -> {os.path.basename(png)}", flush=True)
                except Exception as ex:
                    print(f"{key} {tag}: FAILED {ex}", flush=True)
        doc.Save3(1, byref_i4(), byref_i4())
        app.CloseDoc(doc.GetTitle)


if __name__ == "__main__":
    main(sys.argv[1:])
