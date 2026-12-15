# A condition that stops a guarded move: one signal of the estimated external wrench at the tool,
# compared with a threshold.

# The signal, at the tool, in the guarded motion controller's base frame.
# The force against the motion, N: positive when what the tool touches pushes back along the
# move's direction.
uint8 FORCE_AGAINST_MOTION=0
# The force's magnitude, N.
uint8 FORCE_NORM=1
# The torque's magnitude, N m.
uint8 TORQUE_NORM=2
uint8 signal

# Whether the condition holds when the signal is above the threshold or below it.
uint8 ABOVE=0
uint8 BELOW=1
uint8 comparison

# In the signal's unit.
float64 threshold
