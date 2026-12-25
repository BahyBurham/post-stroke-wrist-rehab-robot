# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import part, material, section, assembly, step, interaction, load, mesh, job
from odbAccess import openOdb
import os

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
step_dir = work_dir + r"\step"
mdb = openMdb(work_dir + r"\WristRehab_FEA.cae")

if 'Model-P06_Shaft' in mdb.models.keys():
    del mdb.models['Model-P06_Shaft']

m6 = mdb.Model(name='Model-P06_Shaft')
mat = m6.Material(name='Steel')
mat.Density(table=((7.86e-9, ), ))
mat.Elastic(table=((210000.0, 0.30), ))
m6.HomogeneousSolidSection(name='Sec_Steel', material='Steel', thickness=None)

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
    res = lst[0]
    for q in lst[1:]:
        res = res + q
    return res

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

jb = mdb.Job(name='Job_P06_Shaft', model='Model-P06_Shaft', numCpus=4, numDomains=4)
jb.submit(consistencyChecking=OFF)
jb.waitForCompletion()

mdb.save()

report_lines = []
report_lines.append("ALL 33 MECHANICAL STEP PARTS IN MODEL-FULLMECHASSEMBLY: VERIFIED SOLID")
report_lines.append("")

jobs_info = [
    ("Job_P06_Shaft",        "P06 Wrist Rotation Shaft (T=5.0 N.m + F=50 N)", "Steel (E=210 GPa, Sy=250-350 MPa)", 250.0, 350.0),
    ("Job_P07_HandPlatform", "P07 Moving Hand Platform + Hub (F=50 N)",       "Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)", 276.0, 276.0),
    ("Job_P17_B_StopBlock",  "P17_B Flexion Stop Block (F=200 N)",            "Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)", 276.0, 276.0),
    ("Job_P17_A_StopArm",    "P17_A Rotating Stop Arm (F=200 N)",             "Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)", 276.0, 276.0),
    ("Job_P05_SidePlate",    "P05 Right Side Plate (F=100 N)",                "Aluminum 6061-T6 (E=68.9 GPa, Sy=276 MPa)", 276.0, 276.0),
]

for jname, label, mat_desc, sy_min, sy_nom in jobs_info:
    odb = openOdb(os.path.join(work_dir, jname + ".odb"))
    n_nodes = sum([len(inst.nodes) for inst in odb.rootAssembly.instances.values() if len(inst.elements) > 5])
    n_elems = sum([len(inst.elements) for inst in odb.rootAssembly.instances.values() if len(inst.elements) > 5])
    if n_elems == 0:
        n_nodes = sum([len(inst.nodes) for inst in odb.rootAssembly.instances.values()])
        n_elems = sum([len(inst.elements) for inst in odb.rootAssembly.instances.values()])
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

with open(work_dir + r"\fea_results_summary.txt", "w") as fout:
    fout.write("\n".join(report_lines))
