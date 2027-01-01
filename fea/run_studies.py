"""
Dock X linear static FEA in SOLIDWORKS Simulation, driven through the API.

Each part is copied to fea/models/ (the CAD originals are not touched); every load case becomes a
static study inside that copy, so the studies can be opened and inspected in SOLIDWORKS afterwards.
Units: N, mm, MPa. Global axes = part axes (z = dock axis).
"""
import json, os, shutil, sys, time, traceback
from swfea import *

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
OUT = os.path.join(HERE, "results")
os.makedirs(MODELS, exist_ok=True)
os.makedirs(OUT, exist_ok=True)

G = 9.80665
F_CONTACT = 71.1        # N  worst single contact peak seen in the validation runs (plain petals); CAD-model max 22.8 N
F_HOOK = 100.0          # N  per hook: 600 N total seal + pogo preload (assumed, see report)
F_PUSH = 6 * 50.0       # N  six leg load cells at their 50 N rating
N_LAUNCH = 20.0         # g  quasi-static launch design load (assumed)
M_CARRIED = 1.552 - 0.584   # kg carried by the active structure (active half minus the structure itself)

# load kinds: ("normal", faces, N)  -> SOLIDWORKS normal force, pushing into the faces
#             ("vector", faces, (Fx,Fy,Fz)) -> force along global axes (Front Plane reference)
#             ("gravity", (ax,ay,az) in g)
STUDIES = [
    dict(key="S1_petal_tip", part="DOCK200_capture_ring_passive", mesh=1.0,
         title="Capture contact: radial load on one petal tip",
         fix=[17], fix_desc="ring underside (seat on the structure)",
         loads=[("vector", [2, 3], (-F_CONTACT, 0, 0))],
         load_desc=f"{F_CONTACT} N radially outward on both finger tips of the 180 deg petal"),
    dict(key="S2_pin_shear", part="DOCK200_capture_ring_passive", mesh=1.0,
         title="Roll keying: tangential load on one guide pin",
         fix=[17], fix_desc="ring underside",
         loads=[("vector", [87], (0, F_CONTACT, 0))],
         load_desc=f"{F_CONTACT} N tangential on the 0 deg guide pin (whole roll/lateral load on one pin)"),
    dict(key="S3_slot_bearing", part="DOCK200_capture_ring_passive", mesh=1.0,
         title="Roll keying: pin bearing on the petal slot",
         fix=[17], fix_desc="ring underside",
         loads=[("normal", [73], F_CONTACT)],
         load_desc=f"{F_CONTACT} N on one side of the slot seat of the 180 deg petal"),
    dict(key="S4_hook_preload", part="DOCK200_hook", mesh=0.6,
         title="Hard capture: hook under preload",
         fix=[6, 1], fix_desc="hook shank base and inner face",
         loads=[("normal", [10], F_HOOK)],
         load_desc=f"{F_HOOK} N on the hook lip (preload per hook)"),
    dict(key="S5_striker_preload", part="DOCK200_striker", mesh=0.5,
         title="Hard capture: striker under preload",
         fix=[0], fix_desc="striker face on the structure wall",
         loads=[("normal", [5], F_HOOK)],
         load_desc=f"{F_HOOK} N from the hook lip"),
    dict(key="S6_structure_preload", part="DOCK200_structure_passive", mesh=2.5,
         title="Hard capture: face and 3 mm web under full preload",
         fix=list(range(7, 15)), fix_desc="8 bolt holes in the flange",
         loads=[("normal", [2, 23], 6 * F_HOOK)],
         load_desc=f"{6 * F_HOOK:.0f} N on the hard-capture face, reacted at the bolts"),
    dict(key="S7_ring_pushoff", part="DOCK200_capture_ring_active", mesh=1.2,
         title="Push-off / retraction: active ring at the leg load-cell limit",
         fix=[23, 33, 43], fix_desc="three leg-joint pads",
         loads=[("normal", [10], F_PUSH)],
         load_desc=f"{F_PUSH:.0f} N axial on the ring face (6 legs x 50 N)"),
    dict(key="S8_latch_hold", part="DOCK200_latch", mesh=0.6,
         title="Soft capture: latch lip holding the other ring",
         fix=[6, 2], fix_desc="latch base and back face",
         loads=[("normal", [13], F_CONTACT)],
         load_desc=f"{F_CONTACT} N on the latch lip (whole separation load on one latch)"),
    dict(key="S9_launch_axial", part="DOCK200_structure_active", mesh=2.5,
         title=f"Launch: {N_LAUNCH:.0f} g axial",
         fix=list(range(7, 15)), fix_desc="8 bolt holes in the flange",
         loads=[("gravity", (0, 0, -N_LAUNCH)),
                ("vector", [0], (0, 0, -M_CARRIED * N_LAUNCH * G))],
         load_desc=f"{N_LAUNCH:.0f} g on the structure + {M_CARRIED * N_LAUNCH * G:.0f} N from the carried "
                   f"{M_CARRIED:.2f} kg on the web"),
    dict(key="S10_launch_lateral", part="DOCK200_structure_active", mesh=2.5,
         title=f"Launch: {N_LAUNCH:.0f} g lateral",
         fix=list(range(7, 15)), fix_desc="8 bolt holes in the flange",
         loads=[("gravity", (N_LAUNCH, 0, 0)),
                ("vector", [0], (M_CARRIED * N_LAUNCH * G, 0, 0))],
         load_desc=f"{N_LAUNCH:.0f} g on the structure + {M_CARRIED * N_LAUNCH * G:.0f} N lateral from the carried mass"),
]


SWLIB = r"F:\3d\SOLIDWORKS\SOLIDWORKS\SOLIDWORKS\lang\english\sldmaterials\solidworks materials.sldmat"
MATS = json.load(open(os.path.join(HERE, "materials.json")))
TI = "Ti-6Al-4VSolution treated and aged (SS)"
MATERIAL = {   # the parts' own SOLIDWORKS materials (design: 7075-T6 rings, 6061-T6 structure, Ti-6Al-4V hooks/strikers/latches)
    "DOCK200_capture_ring_passive": "7075-T6 (SN)", "DOCK200_capture_ring_active": "7075-T6 (SN)",
    "DOCK200_structure_passive": "6061-T6 (SS)", "DOCK200_structure_active": "6061-T6 (SS)",
    "DOCK200_hook": TI, "DOCK200_striker": TI, "DOCK200_latch": TI,
}


def call0(obj, name):
    """no-argument COM method: pywin32 late binding may expose it as a property"""
    v = getattr(obj, name)
    return v() if callable(v) else v


def mat_prop(mat, name):
    for fn in ("GetPropertyByName2", "GetPropertyByName"):
        for flag in (VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False),
                     VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)):
            try:
                v = getattr(mat, fn)(3, name, flag)
                return v[0] if isinstance(v, tuple) else v
            except Exception:
                continue
    return None


def disp_array(objs):
    return VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, objs)


def check(err, what):
    v = err.value if hasattr(err, "value") else err
    if v not in (0, None):
        raise RuntimeError(f"{what} failed, error {v}")


SWS_TRUE_SCALE = 1   # swsDeformType_e: 0 automatic, 1 true scale, 2 user defined


def set_true_scale(res, plot_name):
    """Show the plot's deformed shape at 1:1 instead of SOLIDWORKS' automatic exaggeration."""
    err = byref_i4()
    p = res.GetPlot(plot_name, err)
    if p is None:
        raise RuntimeError(f"GetPlot({plot_name}) failed, err {err.value}")
    return invoke(p, "ShowDeformedPlot", True, SWS_TRUE_SCALE, 1.0, True)


def run_one(app, cw, s):
    src = os.path.join(PARTS, s["part"] + ".SLDPRT")
    dst = os.path.join(MODELS, s["part"] + "_FEA.SLDPRT")
    if not os.path.exists(dst):
        shutil.copy2(src, dst)
    e, w = byref_i4(), byref_i4()
    doc = app.OpenDoc6(dst, 1, 0, "", e, w)
    app.ActivateDoc3(doc.GetTitle, False, 0, byref_i4())
    fs = faces(doc)
    front = doc.FeatureByName("Front Plane")
    cwdoc = cw.ActiveDoc
    sm = cwdoc.StudyManager
    # remove an old study of the same name (re-runs)
    for i in range(sm.StudyCount - 1, -1, -1):
        nm = sm.GetStudy(i).Name
        if nm in (s["key"], "t"):
            sm.DeleteStudy(nm)
    err = byref_i4()
    study = sm.CreateNewStudy3(s["key"], 0, 0, err)
    check(err, "CreateNewStudy3")
    sm.ActiveStudy = sm.StudyCount - 1

    solid = study.SolidManager
    comp = solid.GetComponentAt(0, byref_i4())
    mat_name = MATERIAL[s["part"]]
    r = invoke(solid, "SetLibraryMaterialToAllBodiesByCompName", comp.ComponentName, SWLIB, mat_name)
    print("   material set ->", r, flush=True)
    yld = MATS[mat_name]["SIGYLD"] / 1e6
    E = MATS[mat_name]["EX"] / 1e6

    lbc = study.LoadsAndRestraintsManager
    err = byref_i4()
    lbc.AddRestraint(0, disp_array([fs[i]["face"] for i in s["fix"]]), NOTHING, err)
    check(err, "AddRestraint")

    applied = [0.0, 0.0, 0.0]
    for ld in s["loads"]:
        kind = ld[0]
        err = byref_i4()
        if kind == "normal":
            f = lbc.AddForce2(1, 0, disp_array([fs[i]["face"] for i in ld[1]]), NOTHING, err)
            check(err, "AddForce2 normal")
            call0(f, "ForceBeginEdit")
            f.Unit = 0
            f.NormalForceOrTorqueValue = float(ld[2])
            check(call0(f, "ForceEndEdit"), "ForceEndEdit")
        elif kind == "vector":
            f = lbc.AddForce2(0, 0, disp_array([fs[i]["face"] for i in ld[1]]), front, err)
            check(err, "AddForce2 vector")
            fx, fy, fz = ld[2]
            call0(f, "ForceBeginEdit")
            f.Unit = 0
            f.SetForceComponentValues2(abs(fx) > 0, abs(fy) > 0, abs(fz) > 0, fx, fy, fz)
            check(call0(f, "ForceEndEdit"), "ForceEndEdit")
            applied = [a + b for a, b in zip(applied, ld[2])]
        elif kind == "gravity":
            g = lbc.AddGravity(front, err)
            check(err, "AddGravity")
            call0(g, "GravityBeginEdit")
            g.Unit = 0                          # SI, m/s^2
            ax, ay, az = [v * G for v in ld[1]]
            g.SetGravitationalAcclerationValues(ax, ay, az)
            call0(g, "GravityEndEdit")

    mesh = study.Mesh
    mesh.MesherType = 0
    mesh.Quality = 1                            # high quality (quadratic tetrahedra)
    t0 = time.time()
    r = study.CreateMesh(0, float(s["mesh"]), float(s["mesh"]) * 0.05)
    if r != 0 or mesh.NodeCount == 0:
        mesh.MesherType = 2                     # blended curvature-based mesher as fall-back
        mesh.MaxElementSize = float(s["mesh"]); mesh.MinElementSize = float(s["mesh"]) / 4
        r = study.CreateMesh(0, float(s["mesh"]), float(s["mesh"]) * 0.05)
    check(r, "CreateMesh")
    nodes, elems = mesh.NodeCount, mesh.ElementCount
    r = call0(study, "RunAnalysis")
    check(r, "RunAnalysis")
    t_run = time.time() - t0

    res = study.Results
    err = byref_i4()
    vm = res.GetMinMaxStress(9, 0, 1, NOTHING, 3, err); check(err, "GetMinMaxStress")
    err = byref_i4()
    ur = res.GetMinMaxDisplacement(3, 1, NOTHING, 0, err); check(err, "GetMinMaxDisplacement")
    err = byref_i4()
    rf = None  # GetReactionForcesAndMoments crashed SOLIDWORKS (RPC failure) after S3; its output was not usable anyway
    vm_max, vm_node = float(vm[3]), int(vm[2])
    loc = None
    try:
        x, y, z = (VARIANT(pythoncom.VT_BYREF | pythoncom.VT_R8, 0.0) for _ in range(3))
        mesh.GetNodeLocation(vm_node, x, y, z)
        loc = [x.value * 1e3, y.value * 1e3, z.value * 1e3]
    except Exception:
        pass

    out = dict(key=s["key"], title=s["title"], part=s["part"], material=mat_name,
               yield_MPa=yld, E_MPa=E, fixture=s["fix_desc"], load=s["load_desc"],
               mesh_size_mm=s["mesh"], nodes=nodes, elements=elems, solve_s=round(t_run, 1),
               max_von_mises_MPa=vm_max, max_vm_node=vm_node, max_vm_at_mm=loc,
               max_displacement_mm=float(ur[3]), fos=yld / vm_max if vm_max > 0 else None,
               reactions_raw=[float(v) for v in rf] if rf is not None else None)

    # pictures of the default plots, deformed shape at true scale (1:1), not automatic
    for plot, tag in (("Stress1", "stress"), ("Displacement1", "displacement")):
        try:
            set_true_scale(res, plot)
            res.ActivatePlot(plot)
            doc.ShowNamedView2("*Isometric", 7)
            call0(doc, "ViewZoomtofit2")
            png = os.path.join(OUT, f"{s['key']}_{tag}.png")
            doc.Extension.SaveAs3(png, 0, 1, NOTHING, NOTHING, byref_i4(), byref_i4())
        except Exception as ex:
            out.setdefault("notes", []).append(f"{plot} picture: {ex}")

    doc.Save3(1, byref_i4(), byref_i4())
    return out


def main(keys):
    app, cw = app_and_cw()
    app.CloseAllDocuments(True)
    cw.ActiveDoc if False else None
    summary_path = os.path.join(OUT, "summary.json")
    summary = json.load(open(summary_path)) if os.path.exists(summary_path) else {}
    for s in STUDIES:
        if keys and s["key"] not in keys:
            continue
        print(f"== {s['key']}: {s['title']}", flush=True)
        try:
            r = run_one(app, cw, s)
            summary[s["key"]] = r
            print(f"   {r['material']}: VM {r['max_von_mises_MPa']:.2f} MPa, FoS {r['fos']:.1f}, "
                  f"umax {r['max_displacement_mm']:.4f} mm, RF {(r.get('reactions_raw') or [])[:12]}, "
                  f"{r['nodes']} nodes, {r['solve_s']} s", flush=True)
        except Exception as ex:
            traceback.print_exc()
            summary[s["key"]] = dict(key=s["key"], error=str(ex))
        json.dump(summary, open(summary_path, "w"), indent=1)
    # close the FEA copies
    for s in STUDIES:
        try:
            app.CloseDoc(s["part"] + "_FEA.SLDPRT")
        except Exception:
            pass


if __name__ == "__main__":
    main(sys.argv[1:])
