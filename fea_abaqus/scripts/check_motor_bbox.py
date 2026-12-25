from abaqus import *
mdb = openMdb(r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\WristRehab_FullAssembly_FEA.cae")
p = mdb.models['Model-FullMechAssembly'].parts['M_37d_gearmotor_50_70_encoder']
pts = [v.pointOn[0] for v in p.vertices]
xs = [q[0] for q in pts]; ys = [q[1] for q in pts]; zs = [q[2] for q in pts]
with open(r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA\motor_local_bbox.txt", "w") as f:
    f.write("Local BBox: X=[%.3f, %.3f] Y=[%.3f, %.3f] Z=[%.3f, %.3f]\n" % (min(xs),max(xs),min(ys),max(ys),min(zs),max(zs)))
mdb.close()
