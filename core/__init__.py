"""Core abstractions for robot arm motion planning.

This package provides the fundamental building blocks. Import them from their modules:
- core.robot_model: RobotModel (abstract interface for any robot arm), UR5RobotModel
- core.state_space: JointStateSpace (configuration space operations)
- core.collision_manager: CollisionManager, ShapeCollisionManager and the obstacle shapes
- core.kinematics: URDF forward kinematics and UR-family closed-form inverse kinematics
"""

import sys
import warnings

# Pyodide's build of matplotlib 3.10 (the browser notebooks) takes the plain Python ints matplotlib passes when it
# draws text for floats, and warns "The width parameter as float was deprecated in Matplotlib 3.10" (and height, x,
# y). The warning names the line of the learner's cell that laid the figure out, usually plt.tight_layout(), though
# nothing there is wrong. Ignore exactly these four messages, and only in the browser.
FALSE_MATPLOTLIB_FLOAT_WARNING = r"The (width|height|x|y) parameter as float was deprecated in Matplotlib 3\.10"
if sys.platform == "emscripten":
    warnings.filterwarnings("ignore", message=FALSE_MATPLOTLIB_FLOAT_WARNING, category=DeprecationWarning)
