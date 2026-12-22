# Turret of the Intui lathe: the sequence, its motor and the simulated mechanism.
# Original configuration (proprietary, see LICENSE).
#
# A Tcl HAL file, because `info script` finds the Python components next to it from any
# working directory (staged headless inis run from a temporary one).
# Reference: LinuxCNC docs, "HAL TCL files" and INI [HAL]HALFILE.

set here [file dirname [file normalize [info script]]]
# the Python LinuxCNC was built against, where the runner found that it is not `python3`
set python [expr {[info exists ::env(LINUXCNC_PYTHON)] ? $::env(LINUXCNC_PYTHON) : "python3"}]

# the motor: a position planner in motor turns. On the machine a step generator follows it.
loadrt simple_tp names=turret_motor
addf turret_motor.update servo-thread
setp turret_motor.maxaccel $::TURRET(MOTOR_ACCEL)

loadusr -Wn turret-sim $python $here/intui_turret_sim.py
loadusr -Wn turret     $python $here/intui_turret.py

net turret-motor-target turret.motor-target      => turret_motor.target-pos
net turret-motor-vel    turret.motor-vel         => turret_motor.maxvel
net turret-motor-on     turret.motor-enable      => turret_motor.enable
net turret-motor-pos    turret_motor.current-pos => turret-sim.motor-pos turret.motor-pos

net turret-station turret-sim.station => turret.station
net turret-seated  turret-sim.seated  => turret.seated

net x-machine joint.0.pos-fb => turret.x
net turret-machine-on motion.motion-enabled => turret.on

# a loose disc holds G-code motion; jogging stays possible, to move X clear
net turret-hold-motion turret.hold-motion => motion.feed-inhibit

net tool-prep-loop    iocontrol.0.tool-prepare => turret.prepare
net tool-prepared     turret.prepared => iocontrol.0.tool-prepared
net turret-pocket     iocontrol.0.tool-prep-pocket => turret.pocket
net tool-change-loop  iocontrol.0.tool-change => turret.change
net tool-changed      turret.changed => iocontrol.0.tool-changed

# tool in use as float, like the other machines
loadrt conv_sint_real names=turret_station_float
addf turret_station_float servo-thread
net tool-number-s32   iocontrol.0.tool-number => turret_station_float.in
net tool-station-real turret_station_float.out
