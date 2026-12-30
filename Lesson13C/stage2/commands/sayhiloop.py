import math
import numpy as np
import commands2
from commands2 import DeferredCommand, SequentialCommandGroup, cmd

import constants as k
from commands.findobject import FindObject
from  commands.approachbbox import ApproachBBox
from  commands.drivetrajectory import DriveTrajectory
from  commands.tailwag import threeWags


class SayHiLoop(SequentialCommandGroup):
    def __init__(self, camera, drivetrain, arm):
        self.start_pose = None
        self.drivetrain = drivetrain
        
        find_face = FindObject(
            camera, drivetrain,
            step_degrees=k.FINDOBJECT_STEP_DEG,
            pause_seconds=k.FINDOBJECT_PAUSE_SEC,
        )
        approach = ApproachBBox(camera, drivetrain)
        return_to_start = DeferredCommand(
            lambda: DriveTrajectory(
                drivetrain,
                endpoint=self.start_pose,
                in_reverse=True),
            drivetrain,
        )

        super().__init__(
            find_face,
            cmd.runOnce(self.save_start_pose),
            approach.until(lambda: approach.arrived),
            threeWags(arm),
            return_to_start,
        )        

    def save_start_pose(self):
        self.start_pose = self.drivetrain.getPose()
        
