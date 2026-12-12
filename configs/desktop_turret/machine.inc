# Parametric 6-station desktop turret lathe limits & HAL bindings.
# Envelopes match a compact slanted/flat-bed 6-station bench CNC turret lathe.
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = Desktop Turret Lathe (6-station)

[HAL]
HALUI = halui
HALFILE = ../../hal/core_xz_lathe.hal
HALFILE = ../../hal/sim_spindle_encoder.hal
HALFILE = ../../hal/turret_6station.hal
HALFILE = ../../hal/probe_sim.hal

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 16.666667
MAX_LINEAR_VELOCITY = 41.666667
DEFAULT_LINEAR_ACCELERATION = 500.000
MAX_LINEAR_ACCELERATION = 500.000

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 3000.000

[AXIS_X]
MIN_LIMIT = -5.000000
MAX_LIMIT = 63.580000
MAX_VELOCITY = 41.666667
MAX_ACCELERATION = 500.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -5.000000
MAX_LIMIT = 63.580000
MAX_VELOCITY = 41.666667
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -54.850000
MAX_LIMIT = 15.000000
MAX_VELOCITY = 41.666667
MAX_ACCELERATION = 500.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -54.850000
MAX_LIMIT = 15.000000
MAX_VELOCITY = 41.666667
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Unverified: an assumed inertia ramp of 1500 rpm/s plus a first-order lag, not taken
# from a datasheet; it exists to exercise at-speed waits and G96 lag in the GUI sims.
[SPINDLE_SIM]
RAMP_RPM_PER_S = 1500.0
FILTER_GAIN = 0.15
