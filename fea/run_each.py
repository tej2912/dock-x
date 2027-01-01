"""Run each study in its own SOLIDWORKS session (start -> solve one study -> save -> exit),
so result data do not pile up in memory. SOLIDWORKS crashed with ~2.5 GB free when several
ring studies (340 MB of results each) were held in one session."""
import subprocess, sys, time
import win32com.client as w32
from run_studies import STUDIES

PY = sys.executable


def exit_sw():
    try:
        app = w32.GetActiveObject("SldWorks.Application")
    except Exception:
        return
    try:
        app.CloseAllDocuments(True)
        app.ExitApp()
    except Exception:
        pass
    time.sleep(8)


keys = sys.argv[1:] or [s["key"] for s in STUDIES]
for k in keys:
    for attempt in (1, 2):
        r = subprocess.run([PY, "run_studies.py", k], capture_output=True, text=True)
        print(r.stdout.strip(), flush=True)
        failed = "Traceback" in r.stderr + r.stdout
        if failed:
            print("   ERROR:", (r.stderr or r.stdout).strip().splitlines()[-1], flush=True)
        exit_sw()
        if not failed:
            break
        print(f"   retrying {k} in a fresh session", flush=True)
