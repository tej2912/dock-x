import sys
from swfea import *
app, cw = app_and_cw()
for name in sys.argv[1:]:
    doc = open_part(app, name)
    mat = doc.GetMaterialPropertyName2("", VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BSTR, ""))
    fs = faces(doc)
    with open(f"faces_{name}.txt", "w") as fh:
        fh.write(f"{name} material={mat} faces={len(fs)}\n")
        for d in fs: fh.write(fmt(d) + "\n")
    print(name, mat, len(fs))
