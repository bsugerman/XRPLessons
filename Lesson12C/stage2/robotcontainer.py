#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import cv2
import pupil_apriltags as apriltags

import wpilib
from commands2 import Command, cmd
from commands2.button import CommandXboxController, Trigger

from commands.arcadedrive import ArcadeDrive
from commands.drivedistance import DriveDistance

from subsystems.drivetrain import Drivetrain
from subsystems.cvcamera import CVCamera

from commands.followobject import FollowObject, StopWhen
from commands.findobject import FindObject

from helpers import detection

class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the :class:`.Robot`
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    def __init__(self, nocamera=False):
        # The robot's subsystems are defined here
        self.drivetrain = Drivetrain()
        self.targetTagId = None  # In teleop, B can aim at any tag.
        tagDetector = apriltags.Detector(families="tag36h11", quad_decimate=1.0)

        def detectTag(frame, _tracker, _previousBox):
            tagIds = None if self.targetTagId is None else (self.targetTagId,)
            # Decode each frame so we don't keep tracking the previous tag
            # after autonomous switches to the next ID.
            return detection.detect_biggest_apriltag(
                tagDetector, frame, only_these_ids=tagIds
            )

        #### Personalizie this for your camera! ###
        #
        # self.camera = CVCamera(Width, Height, FPS)
        #  Width and Height are in degrees, FPS is frames per second. 
        # Dr. Gene Panov is using a different camera than I did.
        #
        # The NullLab ESP32-S3 Cam Dev Kit with OV3660 camera that I bought
        # has (from OpenCV and ChArUco calibration):
        #  Camera matrix:
        #   [[704.54797376   0.         390.96341743]
        #   [  0.         704.44027258 292.26461797]
        #   [  0.           0.           1.        ]]
        #  Distortion [k1, k2, p1, p2, k3]:
        #   [-0.14400603  0.5187061  -0.00155325  0.002074   -0.61130379]
        #  Horizontal FOV: 59.81 deg
        #  Vertical FOV:   46.66 deg

        self.camera = CVCamera(59.81, 46.66, 10, detector=detectTag)
        if nocamera:
            #self.camera.start(0)  # camera of your laptop
            print("not starting camera at all")
        else:
            self.camera.start(
                "http://192.168.42.21:81/stream",
                cv2.CAP_FFMPEG,
                [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 3000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3000],
            )

        # Assume that joystick "controller" is plugged into channel 0
        self.gamepad = CommandXboxController(0)
        # (you can also use CommandPS4Controller or CommandJoystick, if you prefer those)

        self.configureButtonBindings()

    def configureButtonBindings(self):
        """Use this method to define your button->command mappings"""

        follow_object = FollowObject(
            self.camera,
            self.drivetrain,
            fwd_step_seconds=0
        )
        teleop = Trigger(wpilib.DriverStation.isTeleopEnabled)
        (teleop & self.gamepad.b()).whileTrue(follow_object)

        # Manual driving resumes when the vision command releases the drivetrain.
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.gamepad.getRawAxis(1) if wpilib.DriverStation.isTeleopEnabled() else 0.0,
            lambda: -self.gamepad.getRawAxis(0) if wpilib.DriverStation.isTeleopEnabled() else 0.0,
        )
        self.drivetrain.setDefaultCommand(drive)

    def visitTag(self, tagId: int, stepDegrees: float, nextTarget: Command) -> Command:
        def selectTag():
            self.targetTagId = tagId

        find = FindObject(self.camera, self.drivetrain, step_degrees=stepDegrees)
        follow = FollowObject(self.camera, self.drivetrain, stop_when=StopWhen(maxSize=26))
        finish = DriveDistance(speed=0.5, inches=10, drivetrain=self.drivetrain)

        return cmd.sequence(
            cmd.runOnce(selectTag),
            find.withTimeout(5.0),
            cmd.either(follow.withTimeout(5.0), cmd.none(), lambda: find.found),
            cmd.either(
                cmd.sequence(finish, nextTarget),
                cmd.none(),
                lambda: find.found and follow.reachedTarget,
            ),
        )

    def getAutonomousCommand(self) -> Command:
        secondTag = self.visitTag(2, 15, cmd.none())
        return self.visitTag(1, -15, secondTag).withTimeout(15.0)

    def teleopInit(self):
        self.targetTagId = None
        self.drivetrain.resetOdometry()

    def autonomousInit(self):
        self.drivetrain.resetOdometry()
