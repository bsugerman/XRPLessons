'''
Put all constants here
'''

# constants for the drivetrain:
CountsPerRevolution = 585.0 # physical constant
WheelDiameterInch = 2.3622 # physical constant
DEADBAND = 0.1
DRIVE_kS = 0.5 # feedforward static friction

# constants for the virtual bumper
VIRTUAL_BUMPER_P = 1.0 # tune this!
VIRTUAL_BUMPER_I = 0.0 # probably don't use this. 
VIRTUAL_BUMPER_D = 0.0 # tune this!
VIRTUAL_BUMPER_MAX = 0.4   # start slowing down under this distance (meters)
VIRTUAL_BUMPER_MIN = 0.2   # stop/goal distance (meters)
VIRTUAL_BUMPER_TOL = 0.04  # tolerance (meters)
