'''
Put all constants here
'''

# constants for the drivetrain:
CountsPerRevolution = 585.0 # physical constant
WheelDiameterInch = 2.3622 # physical constant

# driver input
DEADBAND = 0.1

#------------------------------------------------------------------
# constants for the virtual bumper
# ------------------------------------------------------------------

# This exercise uses only P, computed from the two distances below.
VIRTUAL_BUMPER_I = 0.0
VIRTUAL_BUMPER_D = 0.0

# start slowing down under this distance (meters)
VIRTUAL_BUMPER_MAX = 0.4

# stop/goal distance (meters)
VIRTUAL_BUMPER_MIN = 0.2

# Tolerance around the goal (meters). In the band the forward limit is zero.
VIRTUAL_BUMPER_TOL = 0.04
