import commands2
from wpimath.controller import PIDController
from wpilib import Timer

#from commands.aimtodirection import AimToDirection

from subsystems.drivetrain import Drivetrain
from subsystems.cvcamera import CVCamera

import numpy as np
import constants as k

class ApproachBBox(commands2.Command):
    def __init__(self, camera, drivetrain):
        super().__init__()
        self.camera = camera
        self.drivetrain = drivetrain
        self.addRequirements(self.drivetrain)
        self.frame_before_move = 0
        self.arrived = False

        self.yaw_pid = PIDController(k.YAW_kP,0,0)
        self.yaw_pid.enableContinuousInput(-np.pi, np.pi)
        self.yaw_pid.setTolerance(k.YAW_TOLERANCE_RAD)
        self.approach_pid = PIDController(k.APPROACH_PHI_kP,0,0)
        self.approach_pid.setTolerance(k.APPROACH_PHI_TOLERANCE_RAD)

    def _get_detected_object(self):
        '''convenience function to return detection index, yaw, phi'''
        timestamp, index, (x,y), (W,H) = self.camera.get_detected_object()

        # first test for staleness
        if Timer.getFPGATimestamp() - timestamp >= k.STALE_CAMERA_TIME:
            return True, index, None, None
        
        if x is None: # nothing found
            return False, index, None, None
        else:
            return False, index, np.radians(x), np.radians(y+H/2)
        
    def initialize(self):
        self.yaw_pid.reset()
        self.approach_pid.reset()
        self.n_updates = 0
        stale,self.last_idx, yaw, phi = self._get_detected_object()
        self.yaw_pid.setSetpoint(0) # middle of image
        self.approach_pid.setSetpoint(k.APPROACH_PHI_RAD) # top band of image
        self.arrived = False

    def execute(self):
        stale, self.new_idx, yaw_rad, phi_rad = self._get_detected_object()
        # no new frames. stop
        if stale: 
            self.drivetrain.stop()
            return
        # Periodic runs 50 times per sec, but frames taken 10-30 times so
        # sometimes get_detected_object will return the same frame. its OK.
        if self.new_idx <= self.last_idx: 
            return
        self.last_idx = self.new_idx + 0
        # pause if no face or blur
        if yaw_rad is None: 
            self.drivetrain.stop()
            return
        
        self.n_updates += 1

        omega_radps = np.clip(
            self.yaw_pid.calculate(yaw_rad),
            -k.MAX_OMEGA_RADPS,
            k.MAX_OMEGA_RADPS,
            )
        if self.yaw_pid.atSetpoint():
            omega_radps = 0.0
            
        forward_mps = np.clip(
            self.approach_pid.calculate(phi_rad),
            -k.APPROACH_DRIVE_MAX_MPS,
            k.APPROACH_DRIVE_MAX_MPS,
        )
        if self.approach_pid.atSetpoint():
            forward_mps = 0.0

        if self.yaw_pid.atSetpoint() and self.approach_pid.atSetpoint():
            self.arrived = True
            self.drivetrain.stop()
        else:
            if self.n_updates%k.APPROACH_DUTY_CYCLE==0:
                self.drivetrain.stop()
            else:
                self.drivetrain.drive(forward_mps,omega_radps)

    def end(self, interrupted):
        self.drivetrain.stop()
        self.arrived = False
    
    def isFinished(self):
        return False
        
