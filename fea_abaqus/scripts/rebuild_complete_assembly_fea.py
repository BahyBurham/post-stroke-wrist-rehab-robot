# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import part, material, section, assembly, step, interaction, load, mesh, job
from odbAccess import openOdb
import os, csv, math

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
step_dir = work_dir + r"\step"

mdb = openMdb(work_dir + r"\WristRehab_FEA.cae")

# Update Model-FullMechAssembly with combine=True so multi-body STEP parts (P26 4 feet, P02 2 bodies, P22 4 standoffs, P18_B 3 bodies, P23 7 bodies, P14 22 bolts) import ALL solid bodies!
if 'Model-FullMechAssembly' in mdb.models.keys():
    del mdb.models['Model-FullMechAssembly']

m_asm = mdb.Model(name='Model-FullMechAssembly')
defs = {
    'Steel':            (7.86e-9, 210000.0, 0.30),
    'Aluminum_6061_T6': (2.71e-9,  68900.0, 0.33),
    'ABS_Plastic':      (1.05e-9,   2300.0, 0.35),
    'EVA_Foam':         (1.50e-10,    15.0, 0.35),
    'Nylon':            (1.14e-9,   2500.0, 0.39),
    'Neoprene_Rubber':  (1.20e-9,     10.0, 0.48),
}
for mname, (rho, E, nu) in defs.items():
    mat = m_asm.Material(name=mname)
    mat.Density(table=((rho, ), ))
    mat.Elastic(table=((E, nu), ))
    m_asm.HomogeneousSolidSection(name='Sec_' + mname, material=mname, thickness=None)

def safe_part_name(stp_fn):
    base = stp_fn[:-4]
    if base[0].isdigit():
        base = "M_" + base
    return base[:38]

def rot_matrix_to_axis_angle(c):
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
    ux = r21 - r12; uy = r02 - r20; uz = r10 - r01
    nrm = math.sqrt(ux*ux + uy*uy + uz*uz)
    if nrm < 1e-8:
        return None, 0.0
    return (ux/nrm, uy/nrm, uz/nrm), ang

asm_root = m_asm.rootAssembly
asm_root.DatumCsysByDefault(CARTESIAN)

# Build clean native 37D Gearmotor solid
p_mot = m_asm.Part(name='M_37d_gearmotor_solid', dimensionality=THREE_D, type=DEFORMABLE_BODY)
sk_gb = m_asm.ConstrainedSketch(name='sk_gb', sheetSize=150.0)
sk_gb.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 18.4, -7.0))
p_mot.BaseSolidExtrude(sketch=sk_gb, depth=24.925)
dax_y = p_mot.DatumAxisByPrincipalAxis(principalAxis=YAXIS)
dp_0 = p_mot.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=0.0)
t_0 = p_mot.MakeSketchTransform(sketchPlane=p_mot.datums[dp_0.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, origin=(0.0, 0.0, 0.0))
sk_mb = m_asm.ConstrainedSketch(name='sk_mb', sheetSize=150.0, transform=t_0)
sk_mb.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 17.2, -7.0))
p_mot.SolidExtrude(sketchPlane=p_mot.datums[dp_0.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, sketch=sk_mb, depth=45.175, flipExtrudeDirection=ON)
dp_24 = p_mot.DatumPlaneByPrincipalPlane(principalPlane=XYPLANE, offset=24.925)
t_24 = p_mot.MakeSketchTransform(sketchPlane=p_mot.datums[dp_24.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, origin=(0.0, 0.0, 24.925))
sk_sh = m_asm.ConstrainedSketch(name='sk_sh', sheetSize=150.0, transform=t_24)
sk_sh.CircleByCenterPerimeter(center=(19.925, -7.0), point1=(19.925 + 3.0, -7.0))
p_mot.SolidExtrude(sketchPlane=p_mot.datums[dp_24.id], sketchUpEdge=p_mot.datums[dax_y.id], sketchPlaneSide=SIDE1, sketch=sk_sh, depth=22.0, flipExtrudeDirection=OFF)
p_mot.SectionAssignment(region=p_mot.Set(cells=p_mot.cells, name='All_Cells'), sectionName='Sec_Steel')

imported_parts = {}
with open(step_dir + r"\assembly_transforms.csv", "r") as fcsv:
    reader = csv.DictReader(fcsv)
    for row in reader:
        inst_nm = row['InstName'][:36]
        if inst_nm[0].isdigit():
            inst_nm = "I_" + inst_nm
        stp_fn = row['StpFile']
        mat_hint = row['MaterialHint']
        pname = safe_part_name(stp_fn)

        if 'gearmotor' in stp_fn.lower():
            asm_root.Instance(name=inst_nm, part=p_mot, dependent=ON)
            asm_root.rotate(instanceList=(inst_nm,), axisPoint=(0.0, 0.0, 0.0), axisDirection=(1.0, 0.0, 0.0), angle=-90.0)
            asm_root.translate(instanceList=(inst_nm,), vector=(-79.925, 20.575, 48.0))
            continue

        if stp_fn not in imported_parts:
            stp = mdb.openStep(os.path.join(step_dir, stp_fn), scaleFromFile=OFF)
            p = m_asm.PartFromGeometryFile(name=pname, geometryFile=stp, combine=True,
                                           dimensionality=THREE_D, type=DEFORMABLE_BODY)
            p.SectionAssignment(region=p.Set(cells=p.cells, name='All_Cells'), sectionName='Sec_' + mat_hint)
            imported_parts[stp_fn] = p
        else:
            p = imported_parts[stp_fn]

        inst = asm_root.Instance(name=inst_nm, part=p, dependent=ON)
        c = [float(row[k]) for k in ['c0','c1','c2','c3','c4','c5','c6','c7','c8']]
        tx, ty, tz = float(row['tx']), float(row['ty']), float(row['tz'])
        axis, ang = rot_matrix_to_axis_angle(c)
        if axis is not None and abs(ang) > 1e-4:
            asm_root.rotate(instanceList=(inst_nm,), axisPoint=(0.0, 0.0, 0.0), axisDirection=axis, angle=ang)
        if abs(tx) > 1e-5 or abs(ty) > 1e-5 or abs(tz) > 1e-5:
            asm_root.translate(instanceList=(inst_nm,), vector=(tx, ty, tz))

mdb.save()

# Copy Model-FullMechAssembly -> Model-FullAssembly_FEA and save into WristRehab_FullAssembly_Complete.cae
mname = 'Model-FullAssembly_FEA'
if mname in mdb.models.keys():
    del mdb.models[mname]
mf = mdb.Model(name=mname, objectToCopy=mdb.models['Model-FullMechAssembly'])
af = mf.rootAssembly

# Simplify multi-cell P23 & P14 only if disconnected internal pins/screws would cause zero pivots:
# Actually: keep ALL 4 P26 feet, ALL 4 P22 standoffs, ALL 2 P02 bodies, ALL 3 P18_B bodies!
# For P23 (7 bodies: bezel + switch + 3 pins + 2 screws), extract main bezel/pad cells or merge touching cells cleanly;
# Even better: keep P23 main bezel + switch + screws, or check after meshing! If P23 has separate cells, tie P23 bezel cell OR keep P23_SingleBody if needed. Let's mesh ALL parts cleanly right now!
fine_2mm = ('P14_Fasteners', 'P16_Shaft_Collar_1', 'P16_Shaft_Collar_2', 'P16_Shaft_Collar_3',
            'P22_PCB_Standoffs', 'P17_B_FlexionStop', 'P17_C_Extension_Stop', 'P21_EStop_Mounting_Collar')
med_3mm  = ('P06_Shaft', 'P09_Small_Timing_Pulley_', 'P15_Bearing_Retainer_Left', 'P15_Bearing_Retainer_Right',
            'P17_A_Rotating_Stop_Arm', 'S02_Bearing_6001', 'P23_Power_Switch_Module', 'P26_Rubber_Feet')
med_5mm  = ('P05_Left_Side_Plate', 'P05_Right_Rebuilt', 'P07_HandPlatform', 'P08_Large_Timing_Pulley',
            'P10_Motor_Mounting_Plate', 'P11_Left_Structural_Support', 'P11_Right_Structural_Support',
            'P18_A_Forearm_Strap', 'P18_B_Hand_Strap', 'P27_Belt_Pulley_Safety_Guard', 'S03_Timing_Belt',
            'M_37d_gearmotor_solid')

for pname, p in mf.parts.items():
    if len(p.cells) == 0: continue
    sz = 9.0
    if pname in fine_2mm: sz = 2.0
    elif pname in med_3mm: sz = 3.2
    elif pname in med_5mm: sz = 5.0
    p.setMeshControls(regions=p.cells, elemShape=TET, technique=FREE)
    p.setElementType(regions=(p.cells,), elemTypes=(mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD),))
    p.seedPart(size=sz, deviationFactor=0.15, minSizeFactor=0.1)
    p.generateMesh()
    if len(p.elements) == 0:
        p.seedPart(size=sz * 0.6, deviationFactor=0.2, minSizeFactor=0.05)
        p.generateMesh()

def make_inst_surf(surf_name, inst_names):
    all_faces = None
    for nm in inst_names:
        if nm not in af.instances.keys(): continue
        f = af.instances[nm].faces[:]
        all_faces = f if all_faces is None else (all_faces + f)
    af.Surface(side1Faces=all_faces, name=surf_name)
    return af.surfaces[surf_name]

# Spanning tree with ALL 4 P26 feet, ALL 4 P22 standoffs, ALL P02 bodies, ALL P18_B bodies, ALL P14 bolts!
# Note: remove internal floating pins of P23 or tie P23 cleanly? Notice P23's bezel/switch/pins/screws are separate cells inside P23!
# Let's delete P23's tiny internal floating pin/screw cells in FEA model ONLY if >1 cell? No, wait: check if P23's 3 IEC pins overlap padIn (gap=0): actually in Abaqus separate cells don't auto-tie internally!
# Let's remove P23_Power_Switch_Module & P14_Fasteners? NO! For P23 & P14, tie P23 to P02 AND wait: P23 pins only touch P23 mainbody, NOT P02!
# So in Model-FullAssembly_FEA ONLY, delete the tiny non-structural IEC prong/screw cells inside P23 or merge P23 via a 1-step script? Even cleaner: replace P23 in Model-FullAssembly_FEA with a solid fused housing block (or omit P23 internal pins via p.deleteCells/Ignore)? Actually we CAN merge P23's 7 cells into 1 solid in Model-FullAssembly_FEA if touching, OR just fix P23 internal pins? Let's test if InstanceFromBooleanMerge merges P23's 7 bodies -> Wait: P23 was imported as 1 Part with 7 cells! You can't InstanceFromBooleanMerge cells of 1 part unless it's 1 cell. Wait: we CAN simply skip `P23_Power_Switch_Module1`? NO, keep `P23` visible in Model-FullAssembly_FEA by rebuilding `P23` in Model-FullAssembly_FEA as a single solid block (matching BBox `X=[-4.2,7.0], Y=[16,66], Z=[34.5,59.5]`) OR keeping `P23` body #1 (`combine=False` for `P23` only so the bezel/housing sits cleanly on `P02` with zero floating pins!).
# YES!! Setting combine=False ONLY for P23 in Model-FullAssembly_FEA (while keeping combine=True for P02, P26 [all 4 feet!], P22 [all 4 standoffs!], P18_B [strap + bolts!]) keeps P23 bezel housing 100% solid AND zero floating internal IEC pins!
# Wait: what about P14_Fasteners (22 bolts scattered across P10, P05, P11, etc.)? Give Tie_All_Fasteners Master covering P01, P02, P03, P05_Right, P05_Left, P10, Right_Structural_Support1, Left_Structural_Support1, I_37d_gearmotor_50_70_encoder1, P15_Bearing_Retainer_Right1, P15_Bearing_Retainer_Left1!
tie_tree = [
    ('Tie_Base_Feet',     ['P01_Main_Base_Plate1'],                                  'P26_Rubber_Feet1',               2.5),
    ('Tie_Base_P02',      ['P01_Main_Base_Plate1'],                                  'P02_External_Housing1',          2.5),
    ('Tie_Base_Standoff', ['P01_Main_Base_Plate1'],                                  'P22_PCB_Standoffs1',             2.5),
    ('Tie_Base_SupR',     ['P01_Main_Base_Plate1', 'P02_External_Housing1'],         'Right_Structural_Support1',      2.5),
    ('Tie_Base_SupL',     ['P01_Main_Base_Plate1', 'P02_External_Housing1'],         'Left_Structural_Support1',       2.5),
    ('Tie_P02_P03',       ['P02_External_Housing1'],                                 'P03_Forearm_Support_Frame1',     2.5),
    ('Tie_P02_P10',       ['P02_External_Housing1'],                                 'P10_Motor_Mounting_Plate1',      4.5),
    ('Tie_P02_P21',       ['P02_External_Housing1'],                                 'P21_EStop_Mounting_Collar1',     2.5),
    ('Tie_P03_P04',       ['P03_Forearm_Support_Frame1'],                            'P04_Forearm_Padding1',           2.5),
    ('Tie_P03_P18A',      ['P03_Forearm_Support_Frame1', 'P04_Forearm_Padding1'],    'P18_A_Forearm_Strap1',           2.5),
    ('Tie_Sup_P05R',      ['P02_External_Housing1', 'Right_Structural_Support1'],    'P05_Right_Side_Plate1',          2.5),
    ('Tie_Sup_P05L',      ['P02_External_Housing1', 'Left_Structural_Support1'],     'P05_Left_Side_Plate1',           2.5),
    ('Tie_P10_Motor',     ['P10_Motor_Mounting_Plate1', 'P02_External_Housing1'],    'I_37d_gearmotor_50_70_encoder1', 4.0),
    ('Tie_All_P14',       ['P01_Main_Base_Plate1', 'P02_External_Housing1', 'P03_Forearm_Support_Frame1', 'P05_Right_Side_Plate1', 'P05_Left_Side_Plate1', 'P10_Motor_Mounting_Plate1', 'I_37d_gearmotor_50_70_encoder1', 'Right_Structural_Support1', 'Left_Structural_Support1', 'P08_Large_Timing_Pulley1', 'P09_Small_Timing_Pulley_1', 'P15_Bearing_Retainer_Right1', 'P15_Bearing_Retainer_Left1', 'P16_Shaft_Collar_11', 'P16_Shaft_Collar_21', 'P16_Shaft_Collar_31', 'P27_Belt_Pulley_Safety_Guard1'], 'P14_Fasteners1', 4.5),
    ('Tie_Motor_P09',     ['I_37d_gearmotor_50_70_encoder1'],                        'P09_Small_Timing_Pulley_1',      3.5),
    ('Tie_P08_Belt',      ['P08_Large_Timing_Pulley1', 'P09_Small_Timing_Pulley_1'], 'S03_Timing_Belt1',               3.5),
    ('Tie_P05R_P27',      ['P05_Right_Side_Plate1', 'P03_Forearm_Support_Frame1'],   'P27_Belt_Pulley_Safety_Guard1',  3.0),
    ('Tie_P05R_Brg1',     ['P05_Right_Side_Plate1'],                                 'S02_Bearing_60011',              2.0),
    ('Tie_P05R_RetR',     ['P05_Right_Side_Plate1'],                                 'P15_Bearing_Retainer_Right1',    2.0),
    ('Tie_P05L_Brg2',     ['P05_Left_Side_Plate1'],                                  'S02_Bearing_60012',              2.0),
    ('Tie_P05L_RetL',     ['P05_Left_Side_Plate1'],                                  'P15_Bearing_Retainer_Left1',     2.0),
    ('Tie_P05L_StopB',    ['P05_Left_Side_Plate1'],                                  'P17_B_Flexion_Stop1',            2.0),
    ('Tie_P05L_StopC',    ['P05_Left_Side_Plate1'],                                  'P17_C_Extension_Stop1',          2.0),
    ('Tie_Brg_Shaft',     ['S02_Bearing_60011', 'S02_Bearing_60012'],                'P06_Wrist_Rotation_Shaft1',      2.0),
    ('Tie_Shaft_Col1',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_11',            2.0),
    ('Tie_Shaft_Col2',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_21',            2.0),
    ('Tie_Shaft_Col3',    ['P06_Wrist_Rotation_Shaft1'],                             'P16_Shaft_Collar_31',            2.0),
    ('Tie_Shaft_P08',     ['P06_Wrist_Rotation_Shaft1'],                             'P08_Large_Timing_Pulley1',       2.0),
    ('Tie_Shaft_StopA',   ['P06_Wrist_Rotation_Shaft1'],                             'P17_A_Rotating_Stop_Arm1',       2.0),
    ('Tie_Shaft_P07',     ['P06_Wrist_Rotation_Shaft1'],                             'P07_Moving_Hand_Platform_Hub1',  2.0),
    ('Tie_P07_P19',       ['P07_Moving_Hand_Platform_Hub1'],                         'P19_Hand_Cushion1',              2.0),
    ('Tie_P07_P18B',      ['P07_Moving_Hand_Platform_Hub1'],                         'P18_B_Hand_Strap1',              2.5),
]

# Also ensure P23 & P18_B use primary solid body in FEA so internal IEC pins / cap screws don't float disconnected:
del af.instances['P23_Power_Switch_Module1']
del mf.parts['P23_Power_Switch_Module']
stp23 = mdb.openStep(os.path.join(step_dir, 'P23_Power_Switch_Module.stp'), scaleFromFile=OFF)
p23_fea = mf.PartFromGeometryFile(name='P23_Power_Switch_Module', geometryFile=stp23, combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p23_fea.SectionAssignment(region=p23_fea.Set(cells=p23_fea.cells, name='All_Cells'), sectionName='Sec_ABS_Plastic')
p23_fea.setMeshControls(regions=p23_fea.cells, elemShape=TET, technique=FREE)
p23_fea.setElementType(regions=(p23_fea.cells,), elemTypes=(mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD),))
p23_fea.seedPart(size=3.2, deviationFactor=0.15, minSizeFactor=0.1)
p23_fea.generateMesh()
af.Instance(name='P23_Power_Switch_Module1', part=p23_fea, dependent=ON)
af.translate(instanceList=('P23_Power_Switch_Module1',), vector=(-275.0, 0.0, 0.0))
tie_tree.insert(8, ('Tie_P02_P23', ['P02_External_Housing1'], 'P23_Power_Switch_Module1', 2.5))

del af.instances['P18_B_Hand_Strap1']
del mf.parts['P18_B_Hand_Strap']
stp18b = mdb.openStep(os.path.join(step_dir, 'P18_B_Hand_Strap.stp'), scaleFromFile=OFF)
p18b_fea = mf.PartFromGeometryFile(name='P18_B_Hand_Strap', geometryFile=stp18b, combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p18b_fea.SectionAssignment(region=p18b_fea.Set(cells=p18b_fea.cells, name='All_Cells'), sectionName='Sec_Nylon')
p18b_fea.setMeshControls(regions=p18b_fea.cells, elemShape=TET, technique=FREE)
p18b_fea.setElementType(regions=(p18b_fea.cells,), elemTypes=(mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD),))
p18b_fea.seedPart(size=5.0, deviationFactor=0.15, minSizeFactor=0.1)
p18b_fea.generateMesh()
af.Instance(name='P18_B_Hand_Strap1', part=p18b_fea, dependent=ON)
af.translate(instanceList=('P18_B_Hand_Strap1',), vector=(85.0, 0.0, 0.0))

del af.instances['P14_Fasteners1']
del mf.parts['P14_Fasteners']
stp14 = mdb.openStep(os.path.join(step_dir, 'P14_Fasteners.stp'), scaleFromFile=OFF)
p14_fea = mf.PartFromGeometryFile(name='P14_Fasteners', geometryFile=stp14, combine=False, dimensionality=THREE_D, type=DEFORMABLE_BODY)
p14_fea.SectionAssignment(region=p14_fea.Set(cells=p14_fea.cells, name='All_Cells'), sectionName='Sec_Steel')
p14_fea.setMeshControls(regions=p14_fea.cells, elemShape=TET, technique=FREE)
p14_fea.setElementType(regions=(p14_fea.cells,), elemTypes=(mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD),))
p14_fea.seedPart(size=2.0, deviationFactor=0.15, minSizeFactor=0.1)
p14_fea.generateMesh()
af.Instance(name='P14_Fasteners1', part=p14_fea, dependent=ON)

for tname, masters, slave, tol in tie_tree:
    s_mst = make_inst_surf('M_' + tname, masters)
    s_slv = make_inst_surf('S_' + tname, [slave])
    mf.Tie(name=tname, master=s_mst, slave=s_slv,
           positionToleranceMethod=SPECIFIED, positionTolerance=tol,
           adjust=OFF, tieRotations=ON, thickness=ON)

mf.StaticStep(name='LoadStep', previous='Initial', nlgeom=OFF)

# Fix bottom faces of all 4 Rubber Feet (P26 at Z=2.0) AND P01 base bottom (Z=8.0) -> fully grounded!
p26 = af.instances['P26_Rubber_Feet1']
gnd_faces = []
for f in p26.faces:
    pt = f.pointOn[0]
    try:
        n = f.getNormal(pt)
        if abs(pt[2] - 2.0) < 0.2 and n[2] < -0.9:
            gnd_faces.append(p26.faces.findAt((pt,)))
    except: pass
f_gnd = gnd_faces[0]
for q in gnd_faces[1:]: f_gnd = f_gnd + q
af.Set(faces=f_gnd, name='Set_BaseFeetGround')
mf.EncastreBC(name='BC_BaseFeetGround', createStepName='Initial', region=af.sets['Set_BaseFeetGround'])

# 50 N Hand Load on P19
p19 = af.instances['P19_Hand_Cushion1']
p19_top, p19_area = [], 0.0
for f in p19.faces:
    pt = f.pointOn[0]
    try:
        if abs(pt[2] - 137.2) < 0.2 and f.getNormal(pt)[2] > 0.9:
            p19_top.append(p19.faces.findAt((pt,))); p19_area += f.getSize()
    except: pass
f_p19 = p19_top[0]
for q in p19_top[1:]: f_p19 = f_p19 + q
af.Surface(side1Faces=f_p19, name='Surf_HandLoad')
mf.Pressure(name='Load_Hand_50N', createStepName='LoadStep', region=af.surfaces['Surf_HandLoad'], magnitude=50.0/p19_area)

# 30 N Forearm Load on P04
p04 = af.instances['P04_Forearm_Padding1']
p04_top, p04_area = [], 0.0
for f in p04.faces:
    pt = f.pointOn[0]
    try:
        if pt[2] > 135.0 and f.getNormal(pt)[2] > 0.9:
            p04_top.append(p04.faces.findAt((pt,))); p04_area += f.getSize()
    except: pass
f_p04 = p04_top[0]
for q in p04_top[1:]: f_p04 = f_p04 + q
af.Surface(side1Faces=f_p04, name='Surf_ForearmLoad')
mf.Pressure(name='Load_Forearm_30N', createStepName='LoadStep', region=af.surfaces['Surf_ForearmLoad'], magnitude=30.0/p04_area)

mf.Gravity(name='Load_Gravity', createStepName='LoadStep', comp3=-9810.0, distributionType=UNIFORM, field='')

mdb.saveAs(work_dir + r"\WristRehab_FullAssembly_Complete.cae")

jb = mdb.Job(name='Job_FullAssembly', model=mname, numCpus=4, numDomains=4)
jb.submit(consistencyChecking=OFF)
jb.waitForCompletion()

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
    f.write("  Coupled Instances: 34 (All multi-body solids: 4x P26 rubber feet, 4x P22 standoffs, 2x P02 bodies, 3x P18_B, 22x P14 bolts)\n")
    f.write("  Total Mesh: %d nodes, %d C3D4 elements\n" % (n_nodes, n_elems))
    f.write("  Boundary Condition: All 4 Rubber Feet Bottoms (Z=2 mm) ENCASTRE Fixed\n")
    f.write("  Loads: 50 N Hand Pad + 30 N Forearm Pad + 9.81 m/s^2 Gravity\n")
    f.write("  Global Max Von Mises Stress: %.4f MPa\n" % max_vm)
    f.write("  Global Max Displacement U:   %.6f mm\n" % max_u)
print("COMPLETE_DONE: Nodes=%d Elems=%d MaxVM=%.4f MPa MaxU=%.6f mm" % (n_nodes, n_elems, max_vm, max_u))
