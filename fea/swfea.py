"""SOLIDWORKS Simulation helpers for the Dock X FEA studies (pywin32, .venv-gpu)."""
import sys, time, math, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
import pythoncom
import win32com.client as w32
from win32com.client import VARIANT

NOTHING = VARIANT(pythoncom.VT_DISPATCH, None)
PARTS = os.path.join(ROOT, "cad", "SolidWorks_native", "parts")
COSWORKS = r"F:\3d\SOLIDWORKS\SOLIDWORKS\SOLIDWORKS\Simulation\cosworks.dll"

# how SOLIDWORKS is started when it is not running (e.g. after a crash)
SW_SHORTCUT = (os.environ.get("APPDATA", "") + r"\Microsoft\Windows\Start Menu\Programs"
               r"\SOLIDWORKS Tools 2027\SOLIDWORKS Design 2027.lnk")


def sw_app(timeout=240.0):
    """the running SOLIDWORKS; if it is not running, start it from the Start-menu shortcut and wait for it"""
    import os
    import time
    try:
        return w32.GetActiveObject("SldWorks.Application")
    except Exception:
        pass
    print("  SOLIDWORKS not running: starting it from the shortcut", flush=True)
    os.startfile(SW_SHORTCUT)
    t0 = time.time()
    while time.time() - t0 < timeout:
        time.sleep(5.0)
        try:
            app = w32.GetActiveObject("SldWorks.Application")
            time.sleep(10.0)                          # let it finish loading add-ins before driving it
            app.Visible = True
            print(f"  SOLIDWORKS up after {time.time() - t0:.0f} s", flush=True)
            return app
        except Exception:
            continue
    app = w32.Dispatch("SldWorks.Application")       # last resort
    app.Visible = True
    return app


def byref_i4():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)

def app_and_cw():
    app = sw_app()
    cb = app.GetAddInObject("SldWorks.Simulation")
    if cb is not None:
        return app, cb.CosmosWorks
    app.UnloadAddIn(COSWORKS)
    app.LoadAddIn(COSWORKS)
    for _ in range(30):
        cb = app.GetAddInObject("SldWorks.Simulation")
        if cb is not None:
            return app, cb.CosmosWorks
        time.sleep(2)
    raise RuntimeError("Simulation add-in object not available")

def open_part(app, name):
    path = os.path.join(PARTS, name + ".SLDPRT")
    e, w = byref_i4(), byref_i4()
    doc = app.OpenDoc6(path, 1, 0, "", e, w)
    if doc is None:
        raise RuntimeError(f"open failed {path} err={e.value}")
    app.ActivateDoc3(doc.GetTitle, False, 0, byref_i4())
    return doc

def faces(doc):
    """list of dicts: idx, face obj, type, area mm2, centre mm (bbox), normal/axis, radius"""
    out = []
    bodies = doc.GetBodies2(0, True)
    k = 0
    for b in bodies:
        for f in b.GetFaces():
            s = f.GetSurface
            box = f.GetBox
            c = [(box[i] + box[i + 3]) / 2 * 1e3 for i in range(3)]
            d = dict(idx=k, face=f, area=f.GetArea * 1e6, c=c,
                     box=[v * 1e3 for v in box], typ="other", n=None, r=None)
            if s.IsPlane:
                p = s.PlaneParams
                n = list(p[0:3])
                if f.FaceInSurfaceSense:
                    n = [-v for v in n]
                d.update(typ="plane", n=n)
            elif s.IsCylinder:
                p = s.CylinderParams
                d.update(typ="cyl", n=list(p[3:6]), r=p[6] * 1e3, o=[v * 1e3 for v in p[0:3]])
            elif s.IsCone:
                d.update(typ="cone")
            out.append(d)
            k += 1
    return out

def fmt(d):
    n = "" if d["n"] is None else " n=(%.2f,%.2f,%.2f)" % tuple(d["n"])
    r = "" if d["r"] is None else " r=%.2f" % d["r"]
    return "%3d %-5s A=%8.1f c=(%7.1f,%7.1f,%7.1f)%s%s z=[%.1f,%.1f]" % (
        d["idx"], d["typ"], d["area"], *d["c"], n, r, d["box"][2], d["box"][5])


def invoke(obj, name, *args):
    """call a COM method explicitly as a METHOD (late binding sometimes guesses property)"""
    ole = obj._oleobj_
    dispid = ole.GetIDsOfNames(name)
    r = ole.Invoke(dispid, 0, pythoncom.DISPATCH_METHOD, True, *args)
    if type(r).__name__ == "PyIDispatch":
        return w32.Dispatch(r)
    return r
