# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import part, material, section, assembly, step, interaction, load, mesh, job
from odbAccess import openOdb
import os, csv, math

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
step_dir = work_dir + r"\step"

mdb = Mdb()

def add_all_materials(model):
    defs = {
        'Steel':            (7.86e-9, 210000.0, 0.30),
        'Aluminum_6061_T6': (2.71e-9,  68900.0, 0.33),
        'ABS_Plastic':      (1.05e-9,   2300.0, 0.35),
        'EVA_Foam':         (1.50e-10,    15.0, 0.35),
        'Nylon':            (1.14e-9,   2500.0, 0.39),
        'Neoprene_Rubber':  (1.20e-9,     10.0, 0.48),
    }
    for mname, (rho, E, nu) in defs.items():
        mat = model.Material(name=mname)
        mat.Density(table=((rho, ), ))
        mat.Elastic(table=((E, nu), ))
        model.HomogeneousSolidSection(name='Sec_' + mname, material=mname, thickness=None)

def safe_part_name(stp_fn):
    base = stp_fn[:-4]
    if base[0].isdigit():
        base = "M_" + base
    return base[:38]

def rot_matrix_to_axis_angle(c):
    # CATIA GetComponents stores column vectors: e_x=(c0,c1,c2), e_y=(c3,c4,c5), e_z=(c6,c7,c8)
    r00, r10, r20 = c[0], c[1], c[2]
    r01, r11, r21 = c[3], c[4], c[5]
    r02, r12, r22 = c[6], c[7], c[8]
    trace = r00 + r11 + r22
    cos_th = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    ang = math.degrees(math.acos(cos_th))
    if ang < 1e-4:
        return None, 0.0
    if abs(ang - 180.0) < 1e-2:
        ax = math.sqrt(max(0.0, (r00 + 1.0) * 0.5))
        ay = math.sqrt(max(0.0, (r11 + 1.0) * 0.5))
        az = math.sqrt(max(0.0, (r22 + 1.0) * 0.5))
        if ax >= ay and ax >= az:
            if r10 + r01 < 0: ay = -ay
            if r20 + r02 < 0: az = -az
        elif ay >= ax and ay >= az:
            if r10 + r01 < 0: ax = -ax
            if r21 + r12 < 0: az = -az
        else:
            if r20 + r02 < 0: ax = -ax
            if r21 + r12 < 0: ay = -ay
        nrm = math.sqrt(ax*ax + ay*ay + az*az) or 1.0
        return (ax/nrm, ay/nrm, az/nrm), 180.0
    ux = r21 - r12
    uy = r02 - r20
    uz = r10 - r01
    nrm = math.sqrt(ux*ux + uy*uy + uz*uz)
    if nrm < 1e-8:
        return None, 0.0
    return (ux/nrm, uy/nrm, uz/nrm), ang

# =========================================================================
# MODEL 1: FULL MECHANICAL ASSEMBLY (All 33 CATIA structural parts + materials)
# =========================================================================
m_asm = mdb.models['Model-1']
mdb.models.changeKey(fromName='Model-1', toName='Model-FullMechAssembly')
m_asm = mdb.models['Model-FullMechAssembly']
add_all_materials(m_asm)

asm_root = m_asm.rootAssembly
asm_root.DatumCsysByDefault(CARTESIAN)

imported_parts = {}
rebuilt_parts = []
failed_parts = []

with open(step_dir + r"\assembly_transforms.csv", "r") as fcsv:
    reader = csv.DictReader(fcsv)
    for row in reader:
        inst_nm = row['InstName'][:36]
        if inst_nm[0].isdigit():
            inst_nm = "I_" + inst_nm
        stp_fn = row['StpFile']
        mat_hint = row['MaterialHint']
        pname = safe_part_name(stp_fn)

        if stp_fn not in imported_parts:
            try:
                stp = mdb.openStep(os.path.join(step_dir, stp_fn), scaleFromFile=OFF)
                p = m_asm.PartFromGeometryFile(name=pname, geometryFile=stp, combine=False,
                                               dimensionality=THREE_D, type=DEFORMABLE_BODY)
                if len(p.cells) == 0:
                    failed_parts.append((stp_fn, "0 solid cells"))
                    p = None
                else:
                    p.SectionAssignment(region=p.Set(cells=p.cells, name='All_Cells'), sectionName='Sec_' + mat_hint)
                    imported_parts[stp_fn] = p
            except Exception as e:
                failed_parts.append((stp_fn, str(e)))
                p = None
        else:
            p = imported_parts[stp_fn]

        if p is not None:
            inst = asm_root.Instance(name=inst_nm, part=p, dependent=ON)
            c = [float(row[k]) for k in ['c0','c1','c2','c3','c4','c5','c6','c7','c8']]
            tx, ty, tz = float(row['tx']), float(row['ty']), float(row['tz'])
            axis, ang = rot_matrix_to_axis_angle(c)
            if axis is not None and abs(ang) > 1e-4:
                asm_root.rotate(instanceList=(inst_nm,), axisPoint=(0.0, 0.0, 0.0), axisDirection=axis, angle=ang)
            if abs(tx) > 1e-5 or abs(ty) > 1e-5 or abs(tz) > 1e-5:
                asm_root.translate(instanceList=(inst_nm,), vector=(tx, ty, tz))

# =========================================================================
# HELPER: Pick faces matching condition
# =========================================================================
def sum_faces(face_list):
    res = face_list[0]
    for q in face_list[1:]:
        res = res + q
    return res

def run_job_and_collect(jname, mname, label, mat_desc, sy_min, sy_nom, report_lines):
    jb = mdb.Job(name=jname, model=mname, numCpus=4, numDomains=4)
    jb.submit(consistencyChecking=OFF)
    jb.waitForCompletion()
    odb = openOdb(os.path.join(work_dir, jname + ".odb"))
    inst_odb = odb.rootAssembly.instances.values()[0]
    n_nodes = len(inst_odb.nodes)
    n_elems = len(inst_odb.elements)
    frame = odb.steps['LoadStep'].frames[-1]
    s_field = frame.fieldOutputs['S'].getSubset(position=INTEGRATION_POINT)
    u_field = frame.fieldOutputs['U']
    max_vm = max([v.mises for v in s_field.values])
    max_u  = max([v.magnitude for v in u_field.values])
    sf_min = sy_min / max_vm if max_vm > 0 else 9999.0
    sf_nom = sy_nom / max_vm if max_vm > 0 else 9999.0
    odb.close()
    report_lines.append("=== %s (%s) ===" % (label, jname))
    report_lines.append("  Material: %s" % mat_desc)
    report_lines.append("  Mesh: %d nodes, %d C3D10 elements" % (n_nodes, n_elems))
    report_lines.append("  Max Von Mises Stress: %.4f MPa" % max_vm)
    report_lines.append("  Max Displacement U:   %.6f mm" % max_u)
    if sy_min != sy_nom:
        report_lines.append("  Safety Factor (SF):   %.2f (at %.0f MPa) to %.2f (at %.0f MPa)" % (sf_min, sy_min, sf_nom, sy_nom))
    else:
        report_lines.append("  Safety Factor (SF):   %.2f (at %.0f MPa)" % (sf_nom, sy_nom))
    report_lines.append("")

report_lines = []
report_lines.append("IMPORTED UNIQUE STEP PARTS: %d | FAILED/0-CELL: %d" % (len(imported_parts), len(failed_parts)))
for fp in failed_parts:
    report_lines.append("  FAILED: %s (%s)" % fp)
report_lines.append("")

# =========================================================================
# STUDY 1: P06 Wrist Rotation Shaft (Steel: 5.0 N*m Torsion + 50 N Bending)
# =========================================================================
m6 = mdb.Model(name='Model-P06_Shaft')
add_all_materials(m6)
p6 = m6.PartFromGeometryFile(name='P06_Shaft', geometryFile=mdb.openStep(step_dir + r"\P06_Shaft.stp", scaleFromFile=OFF),
                             combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
for yval in [-83.0, -75.0, -35.0, 35.0, 48.0, 62.0, 67.0, 75.0]:
    dp = p6.DatumPlaneByPrincipalPlane(principalPlane=XZPLANE, offset=yval)
    p6.PartitionCellByDatumPlane(datumPlane=p6.datums[dp.id], cells=p6.cells)
p6.SectionAssignment(region=p6.Set(cells=p6.cells, name='All_Cells'), sectionName='Sec_Steel')
p6.setMeshControls(regions=p6.cells, elemShape=TET, technique=FREE)
p6.setElementType(regions=(p6.cells,), elemTypes=(mesh.ElemType(elemCode=C3D10, elemLibrary=STANDARD),))
p6.seedPart(size=2.0, deviationFactor=0.1, minSizeFactor=0.1)
p6.generateMesh()

a6 = m6.rootAssembly
a6.DatumCsysByDefault(CARTESIAN)
inst6 = a6.Instance(name='P06_Shaft-1', part=p6, dependent=ON)

def faces_y_cyl(inst, y_lo, y_hi):
    lst = []
    for f in inst.faces:
        pt = f.pointOn[0]
        try:
            n = f.getNormal(pt)
            if abs(n[1]) < 0.2 and y_lo <= pt[1] <= y_hi:
                lst.append(inst.faces.findAt((pt,)))
        except:
            pass
    return sum_faces(lst)

a6.Set(faces=faces_y_cyl(inst6, -83.0, -75.0), name='Bearing_Left')
a6.Set(faces=faces_y_cyl(inst6,  67.0,  75.0), name='Bearing_Right')
a6.Surface(side1Faces=faces_y_cyl(inst6, -35.0, 35.0), name='Surf_Hub')
a6.Surface(side1Faces=faces_y_cyl(inst6,  48.0, 62.0), name='Surf_Pulley')

rp_pul = a6.ReferencePoint(point=(0.0, 55.0, 125.0))
rp_hub = a6.ReferencePoint(point=(0.0,  0.0, 125.0))
rset_pul = a6.Set(referencePoints=(a6.referencePoints[rp_pul.id],), name='RP_Pulley')
rset_hub = a6.Set(referencePoints=(a6.referencePoints[rp_hub.id],), name='RP_Hub')

m6.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)
m6.Coupling(name='Coup_Pulley', controlPoint=rset_pul, surface=a6.surfaces['Surf_Pulley'],
            influenceRadius=WHOLE_SURFACE, couplingType=KINEMATIC,
            u1=ON, u2=OFF, u3=ON, ur1=OFF, ur2=ON, ur3=OFF)
m6.Coupling(name='Coup_Hub', controlPoint=rset_hub, surface=a6.surfaces['Surf_Hub'],
            influenceRadius=WHOLE_SURFACE, couplingType=KINEMATIC,
            u1=ON, u2=ON, u3=ON, ur1=OFF, ur2=ON, ur3=OFF)
m6.DisplacementBC(name='BC_Bearing_Left',  createStepName='Initial', region=a6.sets['Bearing_Left'],  u1=0.0, u2=0.0, u3=0.0)
m6.DisplacementBC(name='BC_Bearing_Right', createStepName='Initial', region=a6.sets['Bearing_Right'], u1=0.0, u3=0.0)
m6.DisplacementBC(name='BC_Hub_Torque',    createStepName='Initial', region=rset_hub, ur2=0.0)
m6.Moment(name='Load_Torque_5Nm', createStepName='LoadStep', region=rset_pul, cm2=5000.0)
m6.ConcentratedForce(name='Load_Hand_50N', createStepName='LoadStep', region=rset_hub, cf3=-50.0)

run_job_and_collect('Job_P06_Shaft', 'Model-P06_Shaft', 'P06 Wrist Rotation Shaft (T=5.0 N.m + F=50 N)', 'Steel (E=210 GPa, Sy=250-350 MPa)', 250.0, 350.0, report_lines)

# =========================================================================
# STUDY 2: P07 Moving Hand Platform + Hub (Al 6061-T6: Bore Fixed, 50 N)
# =========================================================================
m7 = mdb.Model(name='Model-P07_HandPlatform')
add_all_materials(m7)
p7 = m7.PartFromGeometryFile(name='P07_HandPlatform', geometryFile=mdb.openStep(step_dir + r"\P07_HandPlatform.stp", scaleFromFile=OFF),
                             combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p7.SectionAssignment(region=p7.Set(cells=p7.cells, name='All_Cells'), sectionName='Sec_Aluminum_6061_T6')
p7.setMeshControls(regions=p7.cells, elemShape=TET, technique=FREE)
p7.setElementType(regions=(p7.cells,), elemTypes=(mesh.ElemType(elemCode=C3D10, elemLibrary=STANDARD),))
p7.seedPart(size=3.0, deviationFactor=0.1, minSizeFactor=0.1)
p7.generateMesh()

a7 = m7.rootAssembly
a7.DatumCsysByDefault(CARTESIAN)
inst7 = a7.Instance(name='P07_HandPlatform-1', part=p7, dependent=ON)

bore_f, palm_f = [], []
palm_area = 0.0
for f in inst7.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        r_bore = math.sqrt(pt[0]**2 + (pt[2]-125.0)**2)
        if abs(r_bore - 6.0) < 0.3 and abs(n[1]) < 0.2:
            bore_f.append(inst7.faces.findAt((pt,)))
        if abs(pt[2] - 129.0) < 0.1 and n[2] > 0.95 and pt[0] > 20.0:
            palm_f.append(inst7.faces.findAt((pt,)))
            palm_area += f.getSize()
    except:
        pass

a7.Set(faces=sum_faces(bore_f), name='Set_ShaftBore')
a7.Surface(side1Faces=sum_faces(palm_f), name='Surf_PalmTop')
m7.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)
m7.EncastreBC(name='BC_ShaftBore', createStepName='Initial', region=a7.sets['Set_ShaftBore'])
m7.Pressure(name='Load_PalmForce_50N', createStepName='LoadStep', region=a7.surfaces['Surf_PalmTop'], magnitude=50.0/palm_area)

run_job_and_collect('Job_P07_HandPlatform', 'Model-P07_HandPlatform', 'P07 Moving Hand Platform + Hub (F=50 N)', 'Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)', 276.0, 276.0, report_lines)

# =========================================================================
# STUDY 3: P17_B Flexion Stop Block (Al 6061-T6: Base Fixed, 200 N Impact)
# =========================================================================
m17b = mdb.Model(name='Model-P17_B_StopBlock')
add_all_materials(m17b)
p17b = m17b.PartFromGeometryFile(name='P17_B_FlexionStop', geometryFile=mdb.openStep(step_dir + r"\P17_B_FlexionStop.stp", scaleFromFile=OFF),
                                 combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p17b.SectionAssignment(region=p17b.Set(cells=p17b.cells, name='All_Cells'), sectionName='Sec_Aluminum_6061_T6')
p17b.setMeshControls(regions=p17b.cells, elemShape=TET, technique=FREE)
p17b.setElementType(regions=(p17b.cells,), elemTypes=(mesh.ElemType(elemCode=C3D10, elemLibrary=STANDARD),))
p17b.seedPart(size=1.2, deviationFactor=0.1, minSizeFactor=0.1)
p17b.generateMesh()

a17b = m17b.rootAssembly
a17b.DatumCsysByDefault(CARTESIAN)
inst17b = a17b.Instance(name='P17_B_FlexionStop-1', part=p17b, dependent=ON)
a17b.Set(faces=inst17b.faces.findAt(((0.0, 0.0, 0.0),)), name='Set_BaseMount')
a17b.Surface(side1Faces=inst17b.faces.findAt(((6.0, 0.0, 6.5),)), name='Surf_ImpactFace')
m17b.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)
m17b.EncastreBC(name='BC_BaseMount', createStepName='Initial', region=a17b.sets['Set_BaseMount'])
m17b.Pressure(name='Load_Impact_200N', createStepName='LoadStep', region=a17b.surfaces['Surf_ImpactFace'], magnitude=200.0/156.0)

run_job_and_collect('Job_P17_B_StopBlock', 'Model-P17_B_StopBlock', 'P17_B Flexion Stop Block (F=200 N)', 'Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)', 276.0, 276.0, report_lines)

# =========================================================================
# STUDY 4: P17_A Rotating Stop Arm (Al 6061-T6: Dia12 Bore Fixed, 200 N Tip Impact)
# =========================================================================
m17a = mdb.Model(name='Model-P17_A_StopArm')
add_all_materials(m17a)
p17a = m17a.PartFromGeometryFile(name='P17_A_Rotating_Stop_Arm', geometryFile=mdb.openStep(step_dir + r"\P17_A_Rotating_Stop_Arm.stp", scaleFromFile=OFF),
                                 combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
dp_tip = p17a.DatumPlaneByPrincipalPlane(principalPlane=YZPLANE, offset=20.0)
p17a.PartitionCellByDatumPlane(datumPlane=p17a.datums[dp_tip.id], cells=p17a.cells)
p17a.SectionAssignment(region=p17a.Set(cells=p17a.cells, name='All_Cells'), sectionName='Sec_Aluminum_6061_T6')
p17a.setMeshControls(regions=p17a.cells, elemShape=TET, technique=FREE)
p17a.setElementType(regions=(p17a.cells,), elemTypes=(mesh.ElemType(elemCode=C3D10, elemLibrary=STANDARD),))
p17a.seedPart(size=1.5, deviationFactor=0.1, minSizeFactor=0.1)
p17a.generateMesh()

a17a = m17a.rootAssembly
a17a.DatumCsysByDefault(CARTESIAN)
inst17a = a17a.Instance(name='P17_A_StopArm-1', part=p17a, dependent=ON)

arm_bore, arm_hit = [], []
hit_area = 0.0
for f in inst17a.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if abs(math.sqrt(pt[0]**2 + pt[1]**2) - 6.0) < 0.3 and abs(n[2]) < 0.2:
            arm_bore.append(inst17a.faces.findAt((pt,)))
        if pt[0] > 20.5 and pt[1] < -3.5 and n[1] < -0.9:
            arm_hit.append(inst17a.faces.findAt((pt,)))
            hit_area += f.getSize()
    except:
        pass

a17a.Set(faces=sum_faces(arm_bore), name='Set_ShaftBore')
a17a.Surface(side1Faces=sum_faces(arm_hit), name='Surf_TipContact')
m17a.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)
m17a.EncastreBC(name='BC_ShaftBore', createStepName='Initial', region=a17a.sets['Set_ShaftBore'])
m17a.Pressure(name='Load_StopImpact_200N', createStepName='LoadStep', region=a17a.surfaces['Surf_TipContact'], magnitude=200.0/hit_area)

run_job_and_collect('Job_P17_A_StopArm', 'Model-P17_A_StopArm', 'P17_A Rotating Stop Arm (F=200 N)', 'Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)', 276.0, 276.0, report_lines)

# =========================================================================
# STUDY 5: P05 Right Side Plate (Al 6061-T6: Base Z=80 Fixed, 100 N Bearing Load)
# =========================================================================
m5 = mdb.Model(name='Model-P05_SidePlate')
add_all_materials(m5)
p5 = m5.PartFromGeometryFile(name='P05_Right_Rebuilt', geometryFile=mdb.openStep(step_dir + r"\P05_Right_Rebuilt.stp", scaleFromFile=OFF),
                             combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p5.SectionAssignment(region=p5.Set(cells=p5.cells, name='All_Cells'), sectionName='Sec_Aluminum_6061_T6')
p5.setMeshControls(regions=p5.cells, elemShape=TET, technique=FREE)
p5.setElementType(regions=(p5.cells,), elemTypes=(mesh.ElemType(elemCode=C3D10, elemLibrary=STANDARD),))
p5.seedPart(size=3.0, deviationFactor=0.1, minSizeFactor=0.1)
p5.generateMesh()

a5 = m5.rootAssembly
a5.DatumCsysByDefault(CARTESIAN)
inst5 = a5.Instance(name='P05_Right-1', part=p5, dependent=ON)

p5_base, p5_bore = [], []
for f in inst5.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if abs(pt[2] - 80.0) < 0.1 and n[2] < -0.95:
            p5_base.append(inst5.faces.findAt((pt,)))
        if abs(math.sqrt(pt[0]**2 + (pt[2]-125.0)**2) - 14.0) < 0.4 and abs(n[1]) < 0.2:
            p5_bore.append(inst5.faces.findAt((pt,)))
    except:
        pass

a5.Set(faces=sum_faces(p5_base), name='Set_BaseMount')
a5.Surface(side1Faces=sum_faces(p5_bore), name='Surf_BearingSeat')
rp_brg = a5.ReferencePoint(point=(0.0, 75.0, 125.0))
rset_brg = a5.Set(referencePoints=(a5.referencePoints[rp_brg.id],), name='RP_BearingCenter')

m5.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)
m5.Coupling(name='Coup_Bearing', controlPoint=rset_brg, surface=a5.surfaces['Surf_BearingSeat'],
            influenceRadius=WHOLE_SURFACE, couplingType=DISTRIBUTING, weightingMethod=UNIFORM,
            u1=ON, u2=ON, u3=ON, ur1=OFF, ur2=OFF, ur3=OFF)
m5.EncastreBC(name='BC_BaseMount', createStepName='Initial', region=a5.sets['Set_BaseMount'])
m5.ConcentratedForce(name='Load_BearingReaction_100N', createStepName='LoadStep', region=rset_brg, cf3=-100.0)

run_job_and_collect('Job_P05_SidePlate', 'Model-P05_SidePlate', 'P05 Right Side Plate (F=100 N)', 'Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)', 276.0, 276.0, report_lines)

mdb.saveAs(work_dir + r"\WristRehab_FEA.cae")

with open(work_dir + r"\fea_results_summary.txt", "w") as fout:
    fout.write("\n".join(report_lines))
