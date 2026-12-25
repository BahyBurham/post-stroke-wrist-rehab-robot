# -*- coding: utf-8 -*-
from abaqus import *
from abaqusConstants import *
import visualization, os

work_dir = r"D:\Notes\MECHATRONIC DESIGN\02_Abaqus_FEA"
plot_dir = work_dir + r"\plots"

session.graphicsOptions.setValues(backgroundStyle=SOLID, backgroundColor='#FFFFFF')
vp = session.viewports['Viewport: 1']
vp.maximize()
vp.viewportAnnotationOptions.setValues(triad=ON, legend=ON, title=ON, state=ON, annotations=ON, compass=OFF)

openMdb(work_dir + r"\WristRehab_FullAssembly_Complete.cae")
a = mdb.models['Model-FullMechAssembly'].rootAssembly
vp.setValues(displayedObject=a)
vp.assemblyDisplay.setValues(renderStyle=SHADED)
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()
session.printToFile(fileName=plot_dir + r"\FullMechAssembly_Abaqus", format=PNG, canvasObjects=(vp,))

odb = session.openOdb(name=work_dir + r"\Job_FullAssembly.odb")
vp.setValues(displayedObject=odb)
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()

vp.odbDisplay.setPrimaryVariable(variableLabel='S', outputPosition=INTEGRATION_POINT, refinement=(INVARIANT, 'Mises'))
vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
session.printToFile(fileName=plot_dir + r"\FullAssembly_VonMises", format=PNG, canvasObjects=(vp,))

vp.odbDisplay.setPrimaryVariable(variableLabel='U', outputPosition=NODAL, refinement=(INVARIANT, 'Magnitude'))
vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
session.printToFile(fileName=plot_dir + r"\FullAssembly_DispU", format=PNG, canvasObjects=(vp,))

odb.close()
mdb.close()
