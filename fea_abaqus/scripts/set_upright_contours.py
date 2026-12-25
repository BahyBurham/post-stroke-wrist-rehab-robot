from abaqus import *
from abaqusConstants import *
import visualization

vp = session.viewports['Viewport: 1']
vp.view.setViewpoint(viewVector=(0.577, -0.577, 0.577), cameraUpVector=(0.0, 0.0, 1.0))
vp.view.fitView()
vp.odbDisplay.setPrimaryVariable(variableLabel='S', outputPosition=INTEGRATION_POINT, refinement=(INVARIANT, 'Mises'))
vp.odbDisplay.display.setValues(plotState=(CONTOURS_ON_DEF,))
