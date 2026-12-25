# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import visualization, os, sys

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
plot_dir = work_dir + r"\plots"

openMdb(work_dir + r"\WristRehab_FEA.cae")
session.graphicsOptions.setValues(backgroundStyle=SOLID, backgroundColor='#FFFFFF')
vp = session.viewports['Viewport: 1']
vp.maximize()
a = mdb.models['Model-FullMechAssembly'].rootAssembly
vp.setValues(displayedObject=a)
vp.assemblyDisplay.setValues(renderStyle=SHADED)
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()
session.printToFile(fileName=plot_dir + r"\FullMechAssembly_Abaqus", format=PNG, canvasObjects=(vp,))
mdb.close()
