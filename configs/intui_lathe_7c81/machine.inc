# The real Intui lathe (niklasdathe/IntuiLATHE) on a Mesa 7C81 board and a Raspberry Pi 5, for LinuxCNC 2.10. Nothing is built yet: every value is read
# in a manual, calculated or chosen, none is measured. Limits, turret and lid equal configs/intui_lathe/machine.inc (tested).
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = Intui lathe

[HAL]
HALUI = halui
HALFILE = ../../hal/intui_7c81.hal

[EMCMOT]
SERVO_PERIOD = 1000000

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 50.000000
MAX_LINEAR_VELOCITY = 166.666667
DEFAULT_LINEAR_ACCELERATION = 2000.000
MAX_LINEAR_ACCELERATION = 2000.000

# The board on the Pi's header. SPI: hm2_spix(9) tested 50 MHz writing and 33 MHz reading on this board and advises one step less.
[BOARD]
SPI_WRITE_KHZ = 33333
SPI_READ_KHZ = 25000
# the board opens its outputs when it hears nothing for this long
WATCHDOG_NS = 5000000

# RS485: a USB adapter on the Pi
[BUS]
PORT = /dev/ttyUSB0

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 3500.000

[AXIS_X]
MIN_LIMIT = -35.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -35.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000
# following error of the pulses: LinuxCNC sees its own pulses, the drive watches the motor
FERROR = 1.0
MIN_FERROR = 0.2
# pulses per mm: [DRIVES]PULSES_PER_TURN / LEAD, with the sign of the axis
STEP_SCALE = 2000
STEPGEN_MAXVEL = 200.0
STEPGEN_MAXACCEL = 2600.0
# absolute encoder: homing takes the position from the drive and moves nothing
HOME_ABSOLUTE_ENCODER = 2
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -97.500000
MAX_LIMIT = 160.500000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -97.500000
MAX_LIMIT = 160.500000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000
# following error of the pulses: LinuxCNC sees its own pulses, the drive watches the motor
FERROR = 1.0
MIN_FERROR = 0.2
# pulses per mm: [DRIVES]PULSES_PER_TURN / LEAD, with the sign of the axis
STEP_SCALE = 2000
STEPGEN_MAXVEL = 200.0
STEPGEN_MAXACCEL = 2600.0
# absolute encoder: homing takes the position from the drive and moves nothing
HOME_ABSOLUTE_ENCODER = 2
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

# Axis drives (StepperOnline A6-RS 400 W) and their mains (hal/drive_power.py).
[DRIVES]
# mm per motor turn: screws SFU2005 and SFU1605, X belt 21:21
LEAD = 5.0
# electronic gear of the drive: 0.5 um per pulse; 10 m/min need 333 kHz, the drive's fast input takes 4 MHz
PULSES_PER_TURN = 10000
# chosen: 1 MHz at most; the drive wants pulses of 125 ns or more
PULSE_NS = 500
# assumed: the manual's figure for the direction signal was not found
DIR_NS = 2000
X_SIGN = 1
Z_SIGN = 1
# mm the drive shows when the axis stands at machine zero. Set once when the lathe is put into service: README, "The real lathe".
X_ZERO = 0
Z_ZERO = 0
# the encoders answer 5 s after switching on (manual), 1 s of reserve
WAKE_S = 6.0
SILENT_S = 10.0
# chosen
CONTACTOR_S = 0.3
LOST_MM = 0.02
BRAKE_S = 3.0

# Spindle drive (StepperOnline A6-RS 1.5 kW, speed mode)
[SPINDLE_DRIVE]
BELT = 1.5
# C04.4B. The interface board gives 5 V at most: 6000 rpm at the motor, 4000 at the spindle
RPM_AT_10V = 12000
RPM_AT_5V = 4000
RAMP_RPM_PER_S = 2000
# the interface board smooths it to a voltage; chosen
PWM_HZ = 20000
# the encoder takes away what offset and belt leave over
TRIM_I = 2.0
TRIM_MAX_RPM = 80
ENCODER_COUNTS = 2400
# negative if the encoder counts backwards at M3
ENCODER_SCALE = 2400
# maker's datasheet
RATED_NM = 4.78

# Hand wheel with 100 clicks per turn
[WHEEL]
# mm per count, four counts per click: 0.01 mm per click, chosen
COUNT = 0.0025

# Turret sequence (hal/intui_turret.py). Values from IntuiLATHE mechanics/params/turret.yaml 0.2.0,
# calculated or read there, nothing is measured. Lengths in mm.
[TURRET]
STATIONS = 8
LIFT = 2.8
# the disc spring (DIN 2093, 63 x 31 x 3.5) at the 8000 N clamp force: mechanics/turret/calc.py spring_travel()
SPRING_TRAVEL = 0.530
SCREW_LEAD = 5.0
# timing belt 48:15, worm 40:1
MOTOR_RATIO = 128.0
FAST_RPM = 2000.0
CLAMP_RPM = 300.0
CLAMP_SHARE = 0.6
# assumed: homing speed, and the motor's acceleration in turns/s^2 (2000 rpm in 0.07 s)
SEARCH_RPM = 1000.0
MOTOR_ACCEL = 500.0
# The disc turns only from this machine X (radius) outwards: the largest part's radius of 50 (requirement
# R10), 0.5 for T1's corner, which turns at 90.5 instead of 90, and 1.5 of clearance (chosen). Jaws that
# hold D100 from outside reach to 62 (assumed there); they are not covered.
SAFE_X = 52.0
# motor driver DM542T: 1600 steps per turn, pulses of 2.5 us and direction 5 us before them (its manual; from memory, unverified)
MOTOR_STEPS = 1600
PULSE_NS = 2600
DIR_NS = 5500
STEPGEN_MAXVEL = 40.0
STEPGEN_MAXACCEL = 650.0

# Lid with its latch and two sensors (hal/lid_lock.py), IntuiLATHE mechanics/docs/safety.md. All values chosen; the coil of
# the latch bears current for less than 5 s (maker).
[LID]
STILL_RPM = 3.0
STILL_S = 0.3
WAIT_S = 30.0
PULSE_S = 0.5
DROP_S = 1.0
# after switching on, the lid must be unlocked and shut once before anything starts, which tries both sensors
TEST_AT_START = 1

# HAL components in Python: interpreter and folder, relative to this one. The headless runners put in
# the interpreter LinuxCNC was built against and the full path.
[PYTHON_HAL]
PYTHON = python3
DIR = ../../hal
