# Shared two-axis metric lathe kinematics, motion, and interpreter defaults.
# Included via `#INCLUDE ../common/base_traj.inc`.

[EMC]
VERSION = 1.1
DEBUG = 0

[RS274NGC]
PARAMETER_FILE = sim.var
RS274NGC_STARTUP_CODE = G21 G18 G7 G90 G40 G80

[EMCMOT]
EMCMOT = motmod
COMM_TIMEOUT = 1.0
BASE_PERIOD = 0
SERVO_PERIOD = 1000000

[TASK]
TASK = milltask
CYCLE_TIME = 0.001

[TRAJ]
COORDINATES = X Z
LINEAR_UNITS = mm
ANGULAR_UNITS = degree

[EMCIO]
CYCLE_TIME = 0.100
TOOL_TABLE = tool.tbl
TOOL_CHANGE_WITH_SPINDLE_ON = 1

[KINS]
KINEMATICS = trivkins coordinates=XZ
JOINTS = 2
