#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import xrp


class Arm:
    """Owns the arm servo.

    Like ``Drivetrain``, this is a MagicBot component. The servo is
    created in ``robot.py`` and injected here by name and type.
    """

    armServo: xrp.XRPServo

    def setup(self) -> None:
        self.angle = 90.0

    def setAngle(self, degrees: float) -> None:
        """Ask the arm to move to an angle.

        The angle is stored here and written to the servo in ``execute()``.
xo        """

        self.angle = degrees

    def execute(self) -> None:
        """Runs every enabled control loop.

        A servo holds its last position, so writing the same angle again
        is harmless. Keeping the write here means the arm always matches
        whatever the most recent ``setAngle()`` call requested.
        """

        self.armServo.setAngle(self.angle)
