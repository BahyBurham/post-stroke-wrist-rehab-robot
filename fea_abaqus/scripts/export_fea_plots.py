# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import visualization
import os, sys

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
plot_dir = work_dir + r"\plots"
if not os.path.exists(plot_dir):
    os.makedirs(plot_dir)

log = open(work_dir + r"\plot_log.txt", "w")
try:
    session.graphicsOptions.setValues(backgroundStyle=SOLID, backgroundColor='#FFFFFF')
    vp = session.viewports['Viewport: 1']
    vp.maximize()
    vp.viewportAnnotationOptions.setValues(
        triad=ON, legend=ON, title=ON, state=ON, annotations=ON, compass=OFF)
    log.write("VP ready\n"); log.flush()

    # 1. Capture Full Mechanical Assembly in Abaqus CAE
    openMdb(work_dir + r"\WristRehab_FEA.cae")
    a = mdb.models['Model-FullMechAssembly'].rootAssembly
    vp.setValues(displayedObject=a)
    vp.view.setValues(session.views['Iso'])
    vp.view.fitView()
    vp.assemblyDisplay.setValues(renderStyle=SHADED)
    session.printToFile(fileName=plot_dir + r"\FullMechAssembly_Abaqus", format=PNG, canvasObjects=(vp,))
    log.write("Saved FullMechAssembly_Abaqus.png\n"); log.flush()

    # 2. Capture Von Mises & Displacement U Contours for all 5 solved ODBs
    jobs = [
        ("Job_P06_Shaft",        "P06_Shaft"),
        ("Job_P07_HandPlatform", "P07_HandPlatform"),
        ("Job_P17_B_StopBlock",  "P17_B_StopBlock"),
        ("Job_P17_A_StopArm",    "P17_A_StopArm"),
        ("Job_P05_SidePlate",    "P05_SidePlate"),
    ]
    for jname, tag in jobs:
        odb = session.openOdb(name=work_dir + "\\" + jname + ".odb")
        vp.setValues(displayedObject=odb)
        vp.view.setValues(session.views['Iso'])
        vp.view.fitView()

        vp.odbDisplay.setPrimaryVariable(variableLabel='S', outputPosition=INTEGRATION_POINT, refinement=(INVARIANT, 'Mises'))
        vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
        session.printToFile(fileName=plot_dir + "\\" + tag + "_VonMises", format=PNG, canvasObjects=(vp,))

        vp.odbDisplay.setPrimaryVariable(variableLabel='U', outputPosition=NODAL, refinement=(INVARIANT, 'Magnitude'))
        vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
        session.printToFile(fileName=plot_dir + "\\" + tag + "_DispU", format=PNG, canvasObjects=(vp,))
        odb.close()
        log.write("Saved plots for " + tag + "\n"); log.flush()

except Exception as e:
    log.write("ERROR: " + str(e) + "\n")
    import traceback
    log.write(traceback.format_exc())
log.close()
os._exit(0)
