from abaqus import *
from abaqusConstants import *
import part

out = open(r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\inspect_out.txt", "w")
step_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\step"
files = [
    ("P06_Shaft", "P06_Shaft.stp"),
    ("P07_HandPlatform", "P07_HandPlatform.stp"),
    ("P17_B_FlexionStop", "P17_B_FlexionStop.stp"),
]
mdb = Mdb()
m = mdb.models['Model-1']
for name, fn in files:
    stp = mdb.openStep(step_dir + "\\" + fn, scaleFromFile=OFF)
    p = m.PartFromGeometryFile(name=name, geometryFile=stp, combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    pts = [v.pointOn[0] for v in p.vertices]
    xs = [q[0] for q in pts]; ys = [q[1] for q in pts]; zs = [q[2] for q in pts]
    props = p.getMassProperties()
    out.write("=== %s ===\n" % name)
    out.write("  Cells=%d Faces=%d Verts=%d Vol=%.2f mm3\n" % (len(p.cells), len(p.faces), len(p.vertices), props['volume']))
    out.write("  BBox: X=[%.2f, %.2f] Y=[%.2f, %.2f] Z=[%.2f, %.2f]\n" % (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)))
    for i, f in enumerate(p.faces):
        pt = f.pointOn[0]
        try:
            n = f.getNormal(pt)
            sz = f.getSize()
            out.write("    Face[%d] Area=%.1f Pt=(%.1f,%.1f,%.1f) N=(%.2f,%.2f,%.2f)\n" % (i, sz, pt[0], pt[1], pt[2], n[0], n[1], n[2]))
        except:
            pass
out.close()
