#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import typing
from pathlib import Path
import cv2
import pupil_apriltags as apriltags

import xrp

import wpilib
from wpimath.geometry import Translation2d, Pose2d, Rotation2d

from commands2.button import CommandXboxController, Trigger
from commands2 import cmd

from subsystems.drivetrain import Drivetrain
from subsystems.cvcamera import CVCamera
from subsystems.arm import Arm

from commands.arcadedrive import ArcadeDrive
from commands.approachbbox import ApproachBBox
from commands.tailwag import threeWags
from commands.sayhiloop import SayHiLoop
from commands.watchgesture import WatchGesture

from helpers import detection
import constants as k






class RobotContainer:
    def __init__(self, nocamera=False) -> None:
        self.status = xrp.XRPOnBoardIO()
        self.drivetrain = Drivetrain()
        self.arm = Arm()
        self.arm.setAngle(k.WAG_CENTER_DEGREES)

        ## 1. detector for faces? 
        model_path = Path(__file__).with_name(
            "resources") / "face_detection_yunet_2023mar.onnx"
        face_detector_model = cv2.FaceDetectorYN.create(
            str(model_path), "", (320, 320), score_threshold=0.8
        )
        def face_detector(frame, tracker, previous_bbox):
            # I don't think we always want to return the biggest face, do we?
            return detection.detect_biggest_face(
                face_detector_model,
                frame,
                previous_bbox,
                tracker
            )

        self.camera = CVCamera(
            k.HORIZONTAL_FOV,
            k.VERTICAL_FOV,
            k.CAMERA_FPS,
            transpose=False,  # Only use if the camera is mounted on its side.
            detector=face_detector,
        )
        if nocamera:
            print("not starting camera at all")
        else:
            self.camera.start(
                "http://192.168.42.21:81/stream",
                cv2.CAP_FFMPEG,
                [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,
                 3000,
                 cv2.CAP_PROP_READ_TIMEOUT_MSEC,
                 3000],
            )
       
        # Assumes a gamepad plugged into channel 0.
        self.gamepad = CommandXboxController(0)

        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.gamepad.getRawAxis(1),
            lambda: self.gamepad.getRawAxis(0),
            square=True,
        )
        self.drivetrain.setDefaultCommand(drive)
        self.configureButtonBindings()

    def configureButtonBindings(self):
        """Use this method to define your button->command mappings"""

        approach = ApproachBBox(
            self.camera,
            self.drivetrain,
        )
        teleop = Trigger(wpilib.DriverStation.isTeleopEnabled)
        (teleop & self.gamepad.b()).whileTrue(approach)
        (teleop & self.gamepad.a()).onTrue(threeWags(self.arm))

        sayHi = SayHiLoop(
            self.camera,
            self.drivetrain,
            self.arm
            )
        (teleop & self.gamepad.x()).whileTrue(sayHi.repeatedly())

        watcher = WatchGesture(self.camera, ['Thumb_Up'])
        (teleop & self.gamepad.y()).onTrue(
            watcher.andThen(
                cmd.either(
                    threeWags(self.arm),
                    cmd.none(),
                    lambda: watcher.finished)
                )
            )

        
    def updateStatusLed(self) -> None:
        self.status.setLed(wpilib.DriverStation.isTeleopEnabled())

    def teleopInit(self) -> None:
        # Start each teleop run with a fresh heading and encoder position.
        self.drivetrain.resetOdometry()

    def getAutonomousCommand(self):
        reset = cmd.runOnce(self.drivetrain.resetOdometry, self.drivetrain)
        greet = SayHiLoop(self.camera, self.drivetrain, self.arm)
        return reset.andThen(greet).withTimeout(15.)

    def autonomousInit(self):
        self.drivetrain.resetOdometry()
    
