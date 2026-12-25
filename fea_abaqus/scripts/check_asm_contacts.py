# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import os

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
mdb = openMdb(work_dir + r"\WristRehab_FEA.cae")
a = mdb.models['Model-FullMechAssembly'].rootAssembly

bboxes = {}
for nm, inst in sorted(a.instances.items()):
    pts = [v.pointOn[0] for v in inst.vertices]
    if not pts:
        # fallback from edges
        pts = [e.pointOn[0] for e in inst.edges]
    xs = [q[0] for q in pts]; ys = [q[1] for q in pts]; zs = [q[2] for q in pts]
    bboxes[nm] = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))

out = open(work_dir + r"\asm_bboxes.txt", "w")
for nm, bb in sorted(bboxes.items()):
    out.write("%-34s | X=[%6.1f,%6.1f] Y=[%6.1f,%6.1f] Z=[%6.1f,%6.1f]\n" % (nm, bb[0],bb[1],bb[2],bb[3],bb[4],bb[5]))

out.write("\n--- NEAR/TOUCHING PAIRS (gap <= 1.5 mm) ---\n")
names = sorted(bboxes.keys())
for i in range(len(names)):
    n1 = names[i]; b1 = bboxes[n1]
    for j in range(i+1, len(names)):
        n2 = names[j]; b2 = bboxes[n2]
        gx = max(0.0, max(b1[0]-b2[1], b2[0]-b1[1]))
        gy = max(0.0, max(b1[2]-b2[3], b2[2]-b1[3]))
        gz = max(0.0, max(b1[4]-b2[5], b2[4]-b1[5]))
        g = max(gx, gy, gz)
        if g <= 1.5:
            out.write("  %s  <-->  %s  (box_gap=%.2f)\n" % (n1, n2, g))
out.close()
mdb.close()
