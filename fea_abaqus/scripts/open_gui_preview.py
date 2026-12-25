# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import visualization

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
vp = session.viewports['Viewport: 1']
vp.maximize()
odb = session.openOdb(name=work_dir + r"\Job_FullAssembly.odb")
vp.setValues(displayedObject=odb)
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()
vp.odbDisplay.setPrimaryVariable(variableLabel='S', outputPosition=INTEGRATION_POINT, refinement=(INVARIANT, 'Mises'))
vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
