# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import visualization, os, time

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
flag_dir = work_dir + r"\app_flags"
if not os.path.exists(flag_dir):
    os.makedirs(flag_dir)

# Clean old flags
for fn in os.listdir(flag_dir):
    try: os.remove(os.path.join(flag_dir, fn))
    except: pass

vp = session.viewports['Viewport: 1']
vp.maximize()

shots = [
    ("Job_FullAssembly.odb",     "S", INTEGRATION_POINT, "Mises",     (0.577, -0.577, 0.577), (0.0, 0.0, 1.0), "01_App_FullAssembly_VonMises"),
    ("Job_FullAssembly.odb",     "U", NODAL,             "Magnitude", (0.577, -0.577, 0.577), (0.0, 0.0, 1.0), "02_App_FullAssembly_DispU"),
    ("Job_P06_Shaft.odb",        "S", INTEGRATION_POINT, "Mises",     (0.577,  0.577, 0.577), (0.0, 1.0, 0.0), "03_App_P06_Shaft_VonMises"),
    ("Job_P07_HandPlatform.odb", "S", INTEGRATION_POINT, "Mises",     (0.577, -0.577, 0.577), (0.0, 0.0, 1.0), "04_App_P07_HandPlatform_VonMises"),
    ("Job_P17_A_StopArm.odb",    "S", INTEGRATION_POINT, "Mises",     (0.577,  0.577, 0.577), (0.0, 0.0, 1.0), "05_App_P17_A_StopArm_VonMises"),
    ("Job_P17_B_StopBlock.odb",  "S", INTEGRATION_POINT, "Mises",     (0.577,  0.577, 0.577), (0.0, 0.0, 1.0), "06_App_P17_B_StopBlock_VonMises"),
    ("Job_P05_SidePlate.odb",    "S", INTEGRATION_POINT, "Mises",     (0.577,  0.577, 0.577), (0.0, 0.0, 1.0), "07_App_P05_SidePlate_VonMises"),
]

opened = {}
for idx, (odb_fn, var, pos, inv, vvec, uvec, tag) in enumerate(shots):
    if odb_fn not in opened:
        opened[odb_fn] = session.openOdb(name=os.path.join(work_dir, odb_fn))
    odb = opened[odb_fn]
    vp.setValues(displayedObject=odb)
    vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
    vp.odbDisplay.setPrimaryVariable(variableLabel=var, outputPosition=pos, refinement=(INVARIANT, inv))
    vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
    vp.view.setViewpoint(viewVector=vvec, cameraUpVector=uvec)
    vp.view.fitView()
    # Wait for Abaqus GUI event loop to repaint contours
    milestone("redraw_" + str(idx))
    time.sleep(0.6)
    flg = os.path.join(flag_dir, "%02d_%s.flag" % (idx, tag))
    with open(flg, "w") as f: f.write(tag)
    # Wait for PowerShell screenshot taker to consume flag
    t0 = time.time()
    while os.path.exists(flg) and (time.time() - t0) < 20.0:
        time.sleep(0.25)

# Reset Viewport to FullAssembly upright Von Mises before leaving Viewer open!
vp.setValues(displayedObject=opened["Job_FullAssembly.odb"])
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()
vp.odbDisplay.setPrimaryVariable(variableLabel='S', outputPosition=INTEGRATION_POINT, refinement=(INVARIANT, 'Mises'))
vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
with open(os.path.join(flag_dir, "DONE.txt"), "w") as f: f.write("DONE")
