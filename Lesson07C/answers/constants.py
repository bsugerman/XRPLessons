'''
Put all constants here
'''

# constants for the drivetrain:
CountsPerRevolution = 585.0 # physical constant
WheelDiameterInch = 2.3622 # physical constant

# driver input
DEADBAND = 0.1

# feedforward static friction
DRIVE_kS = 0.5 

#------------------------------------------------------------------
# constants for the virtual bumper
# ------------------------------------------------------------------

# P is computed in the code
VIRTUAL_BUMPER_I = 0.0 # probably don't use this. 
VIRTUAL_BUMPER_D = 0.0 # tune this!

# start slowing down under this distance (meters)
VIRTUAL_BUMPER_MAX = 0.4

# stop/goal distance (meters)
VIRTUAL_BUMPER_MIN = 0.2

# Tolerance band around the goal (meters). Inside this band the bumper holds
# the robot still instead of creeping.
VIRTUAL_BUMPER_TOL = 0.04  
