import commands2

from commands.aimtodirection import AimToDirection

from subsystems.drivetrain import Drivetrain
from subsystems.cvcamera import CVCamera
from wpimath.geometry import Rotation2d

import constants as k

class StopWhen:
    """
    How close is "close enough", for a given object-following command?
    """
    def __init__(self, maxY=999, minY=-999, maxSize=9999, aimingToleranceDegrees=4):
        """
        When to stop object following
        :param maxY: if the "Y" (pitch) of the object is above this, finish
        :param minY: if the "Y" (pitch) of the object is below this, finish
        :param maxSize: if the angular size of the object is greater than this, finish
        :param aimingToleranceDegrees: heading tolerance in degrees when only aiming
        """
        self.maxY = maxY
        self.minY = minY
        self.maxSize = maxSize
        self.aimingToleranceDegrees = aimingToleranceDegrees


class FollowObject(commands2.Command):
    # if pointing further away than this, do not move forward (rotate
    # towards the object first)

    def __init__(
            self,
            camera: CVCamera,
            drivetrain: Drivetrain,
            fwd_step_seconds=0.5,
            stop_when: StopWhen | None = None,
            omega_max: float = k.MAX_ANGULAR_SPEED_RADPS,
            approach_speed_mps: float = k.FOLLOW_APPROACH_SPEED_MPS):
        super().__init__()

        self.camera0 = camera
        self.stopWhen = stop_when
        self.fwdStepSeconds = fwd_step_seconds
        self.approach_speed_mps = approach_speed_mps
        self.omega_max = omega_max
        self.drivetrain = drivetrain
        self.addRequirements(drivetrain)

        self.finished = False
        self.minDetectionIndex = None
        self.subcommand = None

    def initialize(self):
        self.finished = False
        self.minDetectionIndex = None

    def execute(self):
        # 1. if there is subcommand to go in some direction, just work on executing it
        if self.subcommand is not None:
            if self.subcommand.isFinished():
                self.subcommand.end(False)  # if subcommand is finished, we must end() it
                self.subcommand = None  # and we don't have it anymore
            else:
                self.subcommand.execute()  # otherwise, the subcommand must run

        # 2. otherwise, look at the camera to find target direction, and make a subcommand to go in that direction
        else:
            direction = self.findDirectionFromCamera()
            if direction is not None:
                self.subcommand = self.makeSubcommand(direction)

    def makeSubcommand(self, direction):
        error_rad = (direction - self.drivetrain.getHeading()).radians()

        if abs(error_rad) < k.FOLLOW_YAW_TOLERANCE_RAD and self.fwdStepSeconds > 0:
            drive = AimToDirection(
                direction,
                self.drivetrain,
                max_turn_rate_radps = self.omega_max,
                forward_speed_mps = self.approach_speed_mps
            )
            newSubcommand = drive.withTimeout(self.fwdStepSeconds)
        else:
            newSubcommand = AimToDirection(
                direction,
                self.drivetrain,
                max_turn_rate_radps = self.omega_max,
                )

        self.minDetectionIndex = None  # invalidate the current detection, because the robot is about to move
        newSubcommand.initialize()
        return newSubcommand

    def end(self, interrupted: bool):
        if self.subcommand is not None:
            self.subcommand.end(interrupted)
            self.subcommand = None
        self.drivetrain.stop()

    def isFinished(self) -> bool:
        return self.subcommand is None and self.finished

    def findDirectionFromCamera(self):
        # 1. do we have a freshly detected object from the camera
        t, index, (x, y), size = self.camera0.get_detected_object()
        # ^^ this only works if camera0 is CVCamera, but if you have Limelight/PhotonVision/something else, see below:
        #
        # - if you are using a Limelight camera, you can use code from
        #     https://github.com/epanov1602/CommandRevSwerve/blob/main/Adding_Camera.md
        #   and this line above should be changed to:
        # index, x, y, size = self.camera0.getHB(), self.camera0.getX(), self.camera0.getY(), [self.camera0.getA()]
        # if x == 0.0 and y == 0.0:
        #     x, y = None, None  # Limelight gives us 0.0 instead of None, when it didn't detect anything
        #
        # - if you are using PhotonVision, you probably have enough
        #   experience to modify the LimelightCamera code from the
        #   example above to use the following fields arriving via
        #   NetworkTables: "targetPitch", "targetYaw", "targetArea",
        #   but you have to synthesize your own 'index' out of "rawBytes"
        #   field (more information is at
        #   https://docs.photonvision.org/en/latest/docs/additional-resources/nt-api.html)

        if self.minDetectionIndex is None:
            self.minDetectionIndex = index + 1
            return  # we don't know if we are looking at an old video frame or fresh one => try again at the next frame
        elif index < self.minDetectionIndex:
            return  # not yet, we are still looking at an old frame
        elif x is None:
            if index > self.minDetectionIndex + 50 and self.stopWhen is not None:
                self.finished = True  # no hope: object not detected after looking at >50 frames, and we have a stopWhen
            return

        # 2. if that object was freshly detected, is that close enough for the command to finish?
        if self.stopWhen is not None:
            if self.fwdStepSeconds == 0 and abs(x) < self.stopWhen.aimingToleranceDegrees:
                self.finished = True  # already aiming at it pretty well and not allowed to move to it
                return
            if max(size) > self.stopWhen.maxSize or y > self.stopWhen.maxY or y < self.stopWhen.minY:
                self.finished = True  # looks like the object is very close now, time to finish
                return

        # 3. otherwise we are not done: pick a target direction for the robot to go
        currentDirection = self.drivetrain.getHeading()
        directionToObjectCenter = Rotation2d.fromDegrees(-x)
        return currentDirection.rotateBy(directionToObjectCenter)

