from abaqus import *
from abaqusConstants import *
import part
stp_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\step"
mdb = Mdb()
m = mdb.models['Model-1']
for fn in ["P26_Rubber_Feet.stp", "P22_PCB_Standoffs.stp", "P14_Fasteners.stp"]:
    stp = mdb.openStep(stp_dir + "\\" + fn, scaleFromFile=OFF)
    p = m.PartFromGeometryFile(name=fn[:-4], geometryFile=stp, combine=True, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    with open(r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\multi_test.txt", "a") as f:
        f.write("%s COMBINE=TRUE -> Cells=%d Vol=%.2f\n" % (fn, len(p.cells), p.getMassProperties()['volume']))
