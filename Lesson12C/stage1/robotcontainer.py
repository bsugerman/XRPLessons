#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import typing
from pathlib import Path
import cv2
import pupil_apriltags as apriltags

import wpilib
from wpimath.geometry import Translation2d, Pose2d, Rotation2d

from commands2.button import CommandXboxController
from commands2 import InstantCommand, WaitCommand

from commands.arcadedrive import ArcadeDrive
from commands.drivedistance import DriveDistance

from subsystems.drivetrain import Drivetrain
from subsystems.cvcamera import CVCamera
from subsystems.stopwatch import Stopwatch

from commands.drivetrajectory import DriveTrajectory
from commands.followobject import FollowObject, StopWhen
from commands.findobject import FindObject
from commands.gotopoint import GoToPoint
from commands.followline import FollowLine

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
        self.stopwatch = Stopwatch("race-time")

        ## 1. detector for faces?
        model_path = Path(__file__).with_name("resources") / "face_detection_yunet_2023mar.onnx"
        face_detector_model = cv2.FaceDetectorYN.create(
            str(model_path), "", (320, 320), score_threshold=0.8
        )
        def face_detector(frame, tracker, previous_bbox):
           return detection.detect_biggest_face(face_detector_model, frame, previous_bbox, tracker)

        ## 2. detector for apriltags?
        apriltag_detector_model = apriltags.Detector(families="tag36h11", quad_sigma=0.0, quad_decimate=1.0, decode_sharpening=0.7)
        def apriltag_detector(frame, tracker, previous_bbox, only_these_ids=None):
            return detection.detect_biggest_apriltag(apriltag_detector_model, frame, only_these_ids, tracker)

        ## 3. detector for orange tennis balls?
        def tennis_ball_detector(frame, tracker, previous_bbox, color_hue_range=(5, 15), smallest_size_px=7):
            return detection.detect_biggest_ball(
                frame, color_hue_range, smallest_size_px, detectors="both", previous_xywh=previous_bbox, tracker=tracker,
            )

        ## 4. YOLO detector for objects from Microsoft COCO dataset
        ## to make this work, you need to run "pip install ultralytics" in your terminal
        #from ultralytics import YOLO
        #gamepiece_detector_model = YOLO("yolov10m.pt")
        #def gamepiece_detector(frame, tracker, previous_bbox, classes=["sports ball", "cell phone",]):
        #    return detection.detect_yolo_object(gamepiece_detector_model, frame, valid_classes=classes, tracker=tracker)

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

        self.camera = CVCamera(59.81, 46.66, 10, detector=face_detector)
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
        self.controller = CommandXboxController(0)
        # (you can also use CommandPS4Controller or CommandJoystick, if you prefer those)

        self.configureButtonBindings()

    def configureButtonBindings(self):
        """Use this method to define your button->command mappings"""

        follow_object = FollowObject(
            self.camera,
            self.drivetrain,
            fwd_step_seconds=0
        )
        self.controller.b().whileTrue(follow_object)

        # Manual driving resumes when the vision command releases the drivetrain.
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.controller.getRawAxis(1),  # minus sign, because Xbox stick pushed forward is negative axis value
            lambda: -self.controller.getRawAxis(0),
        )
        self.drivetrain.setDefaultCommand(drive)

    def getAutonomousCommand(self):

        #### ----- all of this is different from Lesson 04C ----- ####
        
        # option 0: use points
        pointA = GoToPoint(97, 0, self.drivetrain)
        pointB = GoToPoint(0, 0, self.drivetrain)
        auto0 = pointA.andThen(pointB)


        # option 1: use trajectories (here it goes to 120 inches
        # ahead, but follows the waypoints for an S curve)
        trajectoryA = DriveTrajectory(
            self.drivetrain,
            endpoint=Pose2d(80, 0, Rotation2d.fromDegrees(0)),
            waypoints=[Translation2d(10, 0), Translation2d(30, 30), Translation2d(30, -30)],
        )
        trajectoryB = DriveTrajectory(
            self.drivetrain,
            endpoint=Pose2d(0, 0, Rotation2d.fromDegrees(180)),
            waypoints=[Translation2d(70, 0), Translation2d(30, -30), Translation2d(30, 30)],
        )
        auto1 = trajectoryA.andThen(trajectoryB)


        # option 2: use visual navigation -- find object and follow
        # object, then find next one etc.
        resetOdometry2 = InstantCommand(self.drivetrain.resetOdometry)

        findA = FindObject(self.camera, self.drivetrain, step_degrees=-15)
        followA = FollowObject(self.camera, self.drivetrain, stop_when=StopWhen(maxSize=26))
        chargeA = DriveDistance(speed=1.0, inches=10, drivetrain=self.drivetrain)

        findB = FindObject(self.camera, self.drivetrain, step_degrees=15)
        followB = FollowObject(self.camera, self.drivetrain, stop_when=StopWhen(maxSize=26))
        chargeB = DriveDistance(speed=1.0, inches=10, drivetrain=self.drivetrain)

        auto2 = (resetOdometry2
                 .andThen(findA).andThen(followA).andThen(chargeA)
                 .andThen(findB).andThen(followB).andThen(chargeB)
                 )
        return auto2

        turn = FindObject(self.camera, self.drivetrain, step_degrees=-15)
        findobject = FollowObject(self. camera, self.drivetrain, stop_when=StopWhen(maxSize=15))
        auto3 = (resetOdometry2
                 .andThen(findobject).andThen(FollowObject) .andThen(findobject)
                 .andThen(findobject) .andThen(FollowObject) .andThen(findobject)
                 )

        # which auto will you use?
        return auto0

    def teleopInit(self):
        self.drivetrain.resetOdometry()

    def autonomousInit(self):
        self.drivetrain.resetOdometry()
