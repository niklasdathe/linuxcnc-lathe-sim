# Machine limits & HAL bindings for Generic 2-axis CNC lathe (Fanuc-style).
# Generic Fanuc-style 2-axis lathe envelope, simulated with a manual QCTP toolchange handshake.
# Values equal the IntuiCAM MachineProfile "generic-fanuc" (travel, feeds, spindle).
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = Generic 2-axis CNC lathe (Fanuc-style)

[HAL]
HALUI = halui
HALFILE = ../../hal/core_xz_lathe.hal
HALFILE = ../../hal/sim_spindle_encoder.hal
HALFILE = ../../hal/manual_toolchange.hal
HALFILE = ../../hal/probe_sim.hal

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 83.333333
MAX_LINEAR_VELOCITY = 333.333333
DEFAULT_LINEAR_ACCELERATION = 500.000
MAX_LINEAR_ACCELERATION = 500.000

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 4000.000

[AXIS_X]
MIN_LIMIT = -5.000000
MAX_LIMIT = 160.000000
MAX_VELOCITY = 333.333333
MAX_ACCELERATION = 500.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -5.000000
MAX_LIMIT = 160.000000
MAX_VELOCITY = 333.333333
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -500.000000
MAX_LIMIT = 30.000000
MAX_VELOCITY = 333.333333
MAX_ACCELERATION = 500.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -500.000000
MAX_LIMIT = 30.000000
MAX_VELOCITY = 333.333333
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Ideal spindle: IntuiCAM's MachineProfile for this machine has no spindle
# acceleration, so the sim reaches commanded speed within one servo period, matching
# what IntuiCAM's cycle-time estimate assumes.
[SPINDLE_SIM]
RAMP_RPM_PER_S = 1000000000.0
FILTER_GAIN = 1.0
