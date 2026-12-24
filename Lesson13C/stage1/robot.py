#!/usr/bin/env python3
#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

# Run the program
# ---------------
#
#    python -m robotpy sim --xrp
#
# Add --nogui to run without the simulation GUI.

import os
import typing

import commands2

from helpers.preview import CameraPreview
from robotcontainer import RobotContainer

NO_ROBOT = os.getenv("XRP3_NO_ROBOT", "0") != "0"
NO_CAMERA = os.getenv("XRP3_NO_CAMERA", "0") != "0"
NO_PREVIEW = os.getenv("XRP3_NO_PREVIEW", "0") != "0"


def find_xrp_ip_address(attempts=3):
    if NO_ROBOT:
        return ""

    import requests

    for attempt in range(attempts):
        for ip in [
            "192.168.42.1",
            "192.168.42.22",
            "192.168.42.23",
            "192.168.42.24",
            "192.168.42.25",
            "192.168.42.25",
        ]:
            try:
                r = requests.get(f'http://{ip}:5000', timeout=3)
                r.raise_for_status()  # Raises a HTTPError if the status is 4xx, 5xxx
                print(f'Robot connected at {ip}')
                return ip
            except (requests.exceptions.ConnectionError, requests.exceptions.Timeout) as e:
                print(f"Robot not available to connect at {ip}: {e}")

    raise Exception("Cannot find an XRP robot at any IP addresses tried. Are we connected to the right WiFi network?")


# If your XRP isn't at the default port, set that here
os.environ["HALSIMXRP_PORT"] = "3540"
os.environ["HALSIMXRP_HOST"] = find_xrp_ip_address()


class MyRobot(commands2.TimedCommandRobot):
    """A command-based robot whose drivetrain uses wheel velocity control."""

    autonomousCommand: typing.Optional[commands2.Command] = None
    preview: typing.Optional[CameraPreview] = None

    def robotInit(self) -> None:
        self.container = RobotContainer(NO_CAMERA)
        if not NO_CAMERA and not NO_PREVIEW:
            try:
                self.preview = CameraPreview()
                self.container.camera.on_preview_frame = self.preview.submit
            except OSError as error:
                print(f"Could not launch the camera preview: {error}")

    def startCompetition(self) -> None:
        try:
            super().startCompetition()
        finally:
            if self.preview is not None:
                self.preview.close()

    def robotPeriodic(self) -> None:
        self.container.updateStatusLed()

    def disabledInit(self) -> None:
        # The velocity loop is not running while disabled, so write zero
        # voltage to the motors instead of only changing the setpoint.
        self.container.drivetrain.stop()

    def autonomousInit(self) -> None:
        self.autonomousCommand = self.container.getAutonomousCommand()
        if self.autonomousCommand:
            self.autonomousCommand.schedule()

    def teleopInit(self) -> None:
        if self.autonomousCommand:
            self.autonomousCommand.cancel()
        self.container.teleopInit()
