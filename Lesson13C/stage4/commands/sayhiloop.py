import math
import numpy as np
import commands2
from commands2 import DeferredCommand, SequentialCommandGroup, cmd

import constants as k
from commands.findobject import FindObject
from  commands.approachbbox import ApproachBBox
from  commands.drivetrajectory import DriveTrajectory
from  commands.tailwag import threeWags
from commands.watchgesture import WatchGesture

# on the fly command
def sadDog(arm):
    return cmd.sequence(
        cmd.runOnce(lambda: arm.setAngle(k.WAG_CENTER_DEGREES+90),arm),
        cmd.waitSeconds(1)
        ).finallyDo( # put back arm upright if cancelled midway
            lambda interrupted: arm.setAngle(k.WAG_CENTER_DEGREES)
        )
        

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
        watcher = WatchGesture(camera,['Thumb_Up','Thumb_Down'])

        super().__init__(
            find_face,
            cmd.runOnce(self.save_start_pose),
            approach.until(lambda: approach.arrived),
            watcher,
            cmd.either(
                cmd.either( # do if watcher.finished
                    threeWags(arm), # if Thumb_Up
                    sadDog(arm),    # if Thumb_Down
                    lambda: 'Thumb_Up' in watcher.gestures # condition
                ), 
                cmd.none(), # do if not watcher.finished
                lambda: watcher.finished), # condition
            return_to_start,
        )        

    def save_start_pose(self):
        self.start_pose = self.drivetrain.getPose()
        
