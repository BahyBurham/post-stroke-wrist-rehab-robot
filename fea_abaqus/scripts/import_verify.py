from abaqus import *
from abaqusConstants import *
import part
import os, csv

step_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\step"
out_path = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\import_verify_report.txt"
f_out = open(out_path, "w")

mdb = Mdb()
m = mdb.models['Model-1']

seen = set()
bad_parts = []
good_count = 0

stp_files = sorted([fn for fn in os.listdir(step_dir) if fn.lower().endswith(".stp")])
for fn in stp_files:
    pname = fn[:-4][:38]
    try:
        stp = mdb.openStep(os.path.join(step_dir, fn), scaleFromFile=OFF)
        p = m.PartFromGeometryFile(name=pname, geometryFile=stp, combine=False,
                                   dimensionality=THREE_D, type=DEFORMABLE_BODY)
        nc = len(p.cells)
        nf = len(p.faces)
        vol = 0.0
        try:
            vol = p.getMassProperties()['volume']
        except:
            pass
        pts = [v.pointOn[0] for v in p.vertices]
        bbox = ""
        if pts:
            xs = [q[0] for q in pts]; ys = [q[1] for q in pts]; zs = [q[2] for q in pts]
            bbox = "X=[%.1f,%.1f] Y=[%.1f,%.1f] Z=[%.1f,%.1f]" % (min(xs),max(xs),min(ys),max(ys),min(zs),max(zs))
        status = "OK" if nc >= 1 and vol > 0.1 else "NO_SOLID"
        if status != "OK":
            bad_parts.append((fn, nc, nf, vol))
        else:
            good_count += 1
        f_out.write("%-36s | %-8s | Cells=%-3d Faces=%-4d Vol=%10.2f | %s\n" % (fn, status, nc, nf, vol, bbox))
        if fn in ("P05_Right_Rebuilt.stp", "P17_A_Rotating_Stop_Arm.stp"):
            for idx, fc in enumerate(p.faces):
                pt = fc.pointOn[0]
                try:
                    n = fc.getNormal(pt)
                    sz = fc.getSize()
                    if sz > 50.0:
                        f_out.write("   Face[%d] Area=%.1f Pt=(%.1f,%.1f,%.1f) N=(%.2f,%.2f,%.2f)\n" % (idx, sz, pt[0], pt[1], pt[2], n[0], n[1], n[2]))
                except:
                    pass
    except Exception as e:
        bad_parts.append((fn, -1, -1, 0.0))
        f_out.write("%-36s | ERROR    | %s\n" % (fn, str(e)))

f_out.write("\nSUMMARY: Good=%d / Total=%d | NeedRebuild=%d\n" % (good_count, len(stp_files), len(bad_parts)))
f_out.close()
