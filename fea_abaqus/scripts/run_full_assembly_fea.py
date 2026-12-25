# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import part, material, section, assembly, step, interaction, load, mesh, job
from odbAccess import openOdb
import os, math, shutil

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
full_cae = work_dir + r"\WristRehab_FullAssembly_FEA.cae"
shutil.copyfile(work_dir + r"\WristRehab_FEA.cae", full_cae)
mdb = openMdb(full_cae)

mname = 'Model-FullAssembly_FEA'
if mname in mdb.models.keys():
    del mdb.models[mname]

mf = mdb.Model(name=mname, objectToCopy=mdb.models['Model-FullMechAssembly'])
af = mf.rootAssembly

# Rebuild M_37d_gearmotor_50_70_encoder as a clean multi-step solid cylinder in Abaqus
# (vendor STEP has an invalid CAD edge that prevents tet meshing)
p_mot = mf.Part(name='M_37d_gearmotor_solid', dimensionality=THREE_D, type=DEFORMABLE_BODY)
sk1 = mf.ConstrainedSketch(name='__profile_mot_body', sheetSize=150.0)
sk1.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 17.5, -7.0))
p_mot.BaseSolidExtrude(sketch=sk1, depth=45.175)
# Offset/translate body to Z = -50.175..-5.0 by extruding gearbox on top and motor below from Z=0:
del mf.parts['M_37d_gearmotor_solid']

p_mot = mf.Part(name='M_37d_gearmotor_solid', dimensionality=THREE_D, type=DEFORMABLE_BODY)
# 1) Spur Gearbox cylinder centered at (19.925, -7.0), Z = 0..24.925
sk_gb = mf.ConstrainedSketch(name='sk_gb', sheetSize=150.0)
sk_gb.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 18.4, -7.0))
p_mot.BaseSolidExtrude(sketch=sk_gb, depth=24.925)
dax_y = p_mot.DatumAxisByPrincipalAxis(principalAxis=YAXIS)
# 2) Motor + Encoder cylinder from Z=0 in -Z direction (45.175 mm)
dp_0 = p_mot.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=0.0)
t_0 = p_mot.MakeSketchTransform(sketchPlane=p_mot.datums[dp_0.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, origin=(0.0, 0.0, 0.0))
sk_mb = mf.ConstrainedSketch(name='sk_mb', sheetSize=150.0, transform=t_0)
sk_mb.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 17.2, -7.0))
p_mot.SolidExtrude(sketchPlane=p_mot.datums[dp_0.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, sketch=sk_mb, depth=45.175, flipExtrudeDirection=ON)
# 3) Output shaft from Z=24.925 outward +22.0 mm (engaging P10 and P09)
dp_24 = p_mot.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=24.925)
t_24 = p_mot.MakeSketchTransform(sketchPlane=p_mot.datums[dp_24.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, origin=(0.0, 0.0, 24.925))
sk_sh = mf.ConstrainedSketch(name='sk_sh', sheetSize=150.0, transform=t_24)
sk_sh.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 3.0, -7.0))
p_mot.SolidExtrude(sketchPlane=p_mot.datums[dp_24.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, sketch=sk_sh, depth=22.0, flipExtrudeDirection=OFF)
# Shift -5 mm along World Y so front gearbox face sits at World Y=45.5 against P10
p_mot.SectionAssignment(region=p_mot.Set(cells=p_mot.cells, name='All_Cells'), sectionName='Sec_Steel')
del af.instances['I_37d_gearmotor_50_70_encoder1']
del mf.parts['M_37d_gearmotor_50_70_encoder']
af.Instance(name='I_37d_gearmotor_50_70_encoder1', part=p_mot, dependent=ON)
af.rotate(instanceList=('I_37d_gearmotor_50_70_encoder1',), axisPoint=(0.0, 0.0, 0.0), axisDirection=(1.0, 0.0, 0.0), angle=-90.0)
af.translate(instanceList=('I_37d_gearmotor_50_70_encoder1',), vector=(-79.925, 20.575, 48.0))

# 1. Mesh all 33 unique solid parts cleanly with C3D4 linear tetrahedra
# Use finer seeds on small/critical parts, coarser on large housing/base/frame
fine_2mm = ('P14_Fasteners', 'P16_Shaft_Collar_1', 'P16_Shaft_Collar_2', 'P16_Shaft_Collar_3',
            'P22_PCB_Standoffs', 'P17_B_FlexionStop', 'P17_C_Extension_Stop', 'P21_EStop_Mounting_Collar')
med_3mm  = ('P06_Shaft', 'P09_Small_Timing_Pulley_', 'P15_Bearing_Retainer_Left', 'P15_Bearing_Retainer_Right',
            'P17_A_Rotating_Stop_Arm', 'S02_Bearing_6001', 'P23_Power_Switch_Module', 'P26_Rubber_Feet')
med_5mm  = ('P05_Left_Side_Plate', 'P05_Right_Rebuilt', 'P07_HandPlatform', 'P08_Large_Timing_Pulley',
            'P10_Motor_Mounting_Plate', 'P11_Left_Structural_Support', 'P11_Right_Structural_Support',
            'P18_A_Forearm_Strap', 'P18_B_Hand_Strap', 'P27_Belt_Pulley_Safety_Guard', 'S03_Timing_Belt',
            'M_37d_gearmotor_50_70_encoder')

total_elems = 0
bad_mesh_parts = []
for pname, p in mf.parts.items():
    if len(p.cells) == 0:
        continue
    sz = 9.0
    if pname in fine_2mm: sz = 2.0
    elif pname in med_3mm: sz = 3.2
    elif pname in med_5mm: sz = 5.0
    try:
        p.setMeshControls(regions=p.cells, elemShape=TET, technique=FREE)
        p.setElementType(regions=(p.cells,), elemTypes=(mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD),))
        p.seedPart(size=sz, deviationFactor=0.15, minSizeFactor=0.1)
        p.generateMesh()
        if len(p.elements) == 0:
            p.seedPart(size=sz * 0.6, deviationFactor=0.2, minSizeFactor=0.05)
            p.generateMesh()
        if len(p.elements) == 0:
            bad_mesh_parts.append((pname, "0 elements"))
        total_elems += len(p.elements)
    except Exception as e:
        bad_mesh_parts.append((pname, str(e)))

with open(work_dir + r"\mesh_audit.txt", "w") as ma:
    ma.write("TotalElems=%d | BadMeshParts=%d\n" % (total_elems, len(bad_mesh_parts)))
    for b in bad_mesh_parts:
        ma.write("  BAD: %s -> %s\n" % b)
if len(bad_mesh_parts) > 0:
    raise RuntimeError("Found invalid mesh parts: " + str([x[0] for x in bad_mesh_parts]))

# Helper: create Surface covering all faces of an instance (or list of instances)
def make_inst_surf(surf_name, inst_names):
    all_faces = None
    for nm in inst_names:
        if nm not in af.instances.keys():
            continue
        inst = af.instances[nm]
        f = inst.faces[:]
        all_faces = f if all_faces is None else (all_faces + f)
    af.Surface(side1Faces=all_faces, name=surf_name)
    return af.surfaces[surf_name]

# 2. Spanning-Tree Tie Constraints rooted at P01_Main_Base_Plate1 (zero duplicate slave surfaces!)
# Format: (tie_name, master_inst_list, slave_inst_name, tol_mm)
tie_tree = [
    ('Tie_Base_Feet',     ['P01_Main_Base_Plate1'],                                  'P26_Rubber_Feet1',               1.5),
    ('Tie_Base_P02',      ['P01_Main_Base_Plate1'],                                  'P02_External_Housing1',          1.5),
    ('Tie_Base_Standoff', ['P01_Main_Base_Plate1'],                                  'P22_PCB_Standoffs1',             1.5),
    ('Tie_Base_SupR',     ['P01_Main_Base_Plate1', 'P02_External_Housing1'],         'Right_Structural_Support1',      1.5),
    ('Tie_Base_SupL',     ['P01_Main_Base_Plate1', 'P02_External_Housing1'],         'Left_Structural_Support1',       1.5),
    ('Tie_P02_P03',       ['P02_External_Housing1'],                                 'P03_Forearm_Support_Frame1',     2.5),
    ('Tie_P02_P10',       ['P02_External_Housing1'],                                 'P10_Motor_Mounting_Plate1',      4.5),
    ('Tie_P02_P21',       ['P02_External_Housing1'],                                 'P21_EStop_Mounting_Collar1',     2.5),
    ('Tie_P02_P23',       ['P02_External_Housing1'],                                 'P23_Power_Switch_Module1',       2.5),
    ('Tie_P03_P04',       ['P03_Forearm_Support_Frame1'],                            'P04_Forearm_Padding1',           2.5),
    ('Tie_P03_P18A',      ['P03_Forearm_Support_Frame1', 'P04_Forearm_Padding1'],    'P18_A_Forearm_Strap1',           2.5),
    ('Tie_Sup_P05R',      ['P02_External_Housing1', 'Right_Structural_Support1'],    'P05_Right_Side_Plate1',          2.5),
    ('Tie_Sup_P05L',      ['P02_External_Housing1', 'Left_Structural_Support1'],     'P05_Left_Side_Plate1',           2.5),
    ('Tie_P10_Motor',     ['P10_Motor_Mounting_Plate1', 'P02_External_Housing1'],    'I_37d_gearmotor_50_70_encoder1', 4.0),
    ('Tie_P10_P14',       ['P10_Motor_Mounting_Plate1', 'I_37d_gearmotor_50_70_encoder1'], 'P14_Fasteners1',           3.0),
    ('Tie_Motor_P09',     ['I_37d_gearmotor_50_70_encoder1'],                        'P09_Small_Timing_Pulley_1',      3.5),
    ('Tie_P08_Belt',      ['P08_Large_Timing_Pulley1', 'P09_Small_Timing_Pulley_1'], 'S03_Timing_Belt1',               3.5),
    ('Tie_P05R_P27',      ['P05_Right_Side_Plate1', 'P03_Forearm_Support_Frame1'],   'P27_Belt_Pulley_Safety_Guard1',  3.0),
    ('Tie_P05R_Brg1',     ['P05_Right_Side_Plate1'],                                 'S02_Bearing_60011',              1.5),
    ('Tie_P05R_RetR',     ['P05_Right_Side_Plate1'],                                 'P15_Bearing_Retainer_Right1',    1.5),
    ('Tie_P05L_Brg2',     ['P05_Left_Side_Plate1'],                                  'S02_Bearing_60012',              1.5),
    ('Tie_P05L_RetL',     ['P05_Left_Side_Plate1'],                                  'P15_Bearing_Retainer_Left1',     1.5),
    ('Tie_P05L_StopB',    ['P05_Left_Side_Plate1'],                                  'P17_B_Flexion_Stop1',            1.5),
    ('Tie_P05L_StopC',    ['P05_Left_Side_Plate1'],                                  'P17_C_Extension_Stop1',          1.5),
    ('Tie_Brg_Shaft',     ['S02_Bearing_60011', 'S02_Bearing_60012'],                'P06_Wrist_Rotation_Shaft1',      1.5),
    ('Tie_Shaft_Col1',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_11',            1.5),
    ('Tie_Shaft_Col2',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_21',            1.5),
    ('Tie_Shaft_Col3',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_31',            1.5),
    ('Tie_Shaft_P08',     ['P06_Wrist_Rotation_Shaft1'],                             'P08_Large_Timing_Pulley1',       1.5),
    ('Tie_Shaft_StopA',   ['P06_Wrist_Rotation_Shaft1'],                             'P17_A_Rotating_Stop_Arm1',       1.5),
    ('Tie_Shaft_P07',     ['P06_Wrist_Rotation_Shaft1'],                             'P07_Moving_Hand_Platform_Hub1',  1.5),
    ('Tie_P07_P19',       ['P07_Moving_Hand_Platform_Hub1'],                         'P19_Hand_Cushion1',              1.5),
    ('Tie_P07_P18B',      ['P07_Moving_Hand_Platform_Hub1'],                         'P18_B_Hand_Strap1',              1.5),
]

for tname, masters, slave, tol in tie_tree:
    s_mst = make_inst_surf('M_' + tname, masters)
    s_slv = make_inst_surf('S_' + tname, [slave])
    mf.Tie(name=tname, master=s_mst, slave=s_slv,
           positionToleranceMethod=SPECIFIED, positionTolerance=tol,
           adjust=OFF, tieRotations=ON, thickness=ON)

# 3. Step, Ground Fixity (P01 bottom Z=8), and Combined Patient Loads
mf.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)

# Fix bottom faces of P01_Main_Base_Plate1 (Z=8.0)
p01 = af.instances['P01_Main_Base_Plate1']
ground_faces = []
for f in p01.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if abs(pt[2] - 8.0) < 0.2 and n[2] < -0.9:
            ground_faces.append(p01.faces.findAt((pt,)))
    except:
        pass
f_gnd = ground_faces[0]
for q in ground_faces[1:]:
    f_gnd = f_gnd + q
af.Set(faces=f_gnd, name='Set_BaseGround')
mf.EncastreBC(name='BC_BaseGround', createStepName='Initial', region=af.sets['Set_BaseGround'])

# Apply 50 N Hand Weight + Resistance on top of P19_Hand_Cushion1 (Z=137.2)
p19 = af.instances['P19_Hand_Cushion1']
p19_top = []
p19_area = 0.0
for f in p19.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if abs(pt[2] - 137.2) < 0.2 and n[2] > 0.9:
            p19_top.append(p19.faces.findAt((pt,)))
            p19_area += f.getSize()
    except:
        pass
f_p19 = p19_top[0]
for q in p19_top[1:]: f_p19 = f_p19 + q
af.Surface(side1Faces=f_p19, name='Surf_HandLoad')
mf.Pressure(name='Load_Hand_50N', createStepName='LoadStep', region=af.surfaces['Surf_HandLoad'], magnitude=50.0/p19_area)

# Apply 30 N Forearm Weight on top of P04_Forearm_Padding1 (Z=137.2)
p04 = af.instances['P04_Forearm_Padding1']
p04_top = []
p04_area = 0.0
for f in p04.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if pt[2] > 135.0 and n[2] > 0.9:
            p04_top.append(p04.faces.findAt((pt,)))
            p04_area += f.getSize()
    except:
        pass
f_p04 = p04_top[0]
for q in p04_top[1:]: f_p04 = f_p04 + q
af.Surface(side1Faces=f_p04, name='Surf_ForearmLoad')
mf.Pressure(name='Load_Forearm_30N', createStepName='LoadStep', region=af.surfaces['Surf_ForearmLoad'], magnitude=30.0/p04_area)

# Apply Gravity (-Z, 9810 mm/s^2)
mf.Gravity(name='Load_Gravity', createStepName='LoadStep', comp3=-9810.0, distributionType=UNIFORM, field='')

mdb.save()

jb = mdb.Job(name='Job_FullAssembly', model=mname, numCpus=4, numDomains=4)
jb.submit(consistencyChecking=OFF)
jb.waitForCompletion()

# 4. Extract global stress & displacement results
odb = openOdb(work_dir + r"\Job_FullAssembly.odb")
n_nodes = sum([len(inst.nodes) for inst in odb.rootAssembly.instances.values()])
n_elems = sum([len(inst.elements) for inst in odb.rootAssembly.instances.values()])
frame = odb.steps['LoadStep'].frames[-1]
s_field = frame.fieldOutputs['S'].getSubset(position=INTEGRATION_POINT)
u_field = frame.fieldOutputs['U']
max_vm = max([v.mises for v in s_field.values])
max_u  = max([v.magnitude for v in u_field.values])
odb.close()

with open(work_dir + r"\full_asm_fea_summary.txt", "w") as f:
    f.write("=== Full Coupled Structural Assembly FEA (Job_FullAssembly) ===\n")
    f.write("  Coupled Instances: 34 (33 unique parts, 33 surface Tie interactions)\n")
    f.write("  Total Mesh: %d nodes, %d C3D4 elements\n" % (n_nodes, n_elems))
    f.write("  Loads: 50 N Hand Pad + 30 N Forearm Pad + 9.81 m/s^2 Gravity\n")
    f.write("  Global Max Von Mises Stress: %.4f MPa\n" % max_vm)
    f.write("  Global Max Displacement U:   %.6f mm\n" % max_u)
print("FULL_ASM_DONE: Nodes=%d Elems=%d MaxVM=%.4f MPa MaxU=%.6f mm" % (n_nodes, n_elems, max_vm, max_u))
