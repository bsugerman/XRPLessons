#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math
import typing

import commands2

from subsystems.drivetrain import Drivetrain

# How much joystick motion to ignore around zero.
DEADBAND = 0.1

# The minimum drive value that actually makes the XRP motors turn. Tune this
# on your own robot: start small, then raise it until the wheels start moving
# as soon as you ask them to.
kS = 0.5


def apply_ks(speed: float, ks: float = kS) -> float:
    """Remap one speed from [0, 1] to [ks, 1] (and keep the sign).

    Apply this to the length of the joystick vector to preserve its direction.
    """
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)


def feedforward(
    fwd: float,
    turn: float,
    ks: float = kS,
    deadband: float = DEADBAND,
) -> tuple[float, float]:
    """Apply deadband and kS feedforward to the *magnitude* of the request.

    Treating forward and turn as the x and y parts of one velocity vector
    keeps the robot's direction unchanged: only the length of the request is
    remapped, so a nearly straight stick command stays nearly straight.
    """
    # Measure the length of the speed request.
    magnitude = math.hypot(fwd, turn)
    if magnitude <= deadband:
        return 0.0, 0.0

    # Rescale the length smoothly from [deadband, 1.0] to [0.0, 1.0].
    norm_mag = min((magnitude - deadband) / (1.0 - deadband), 1.0)

    # Apply kS to the whole request, not to each axis separately.
    scaled_mag = apply_ks(norm_mag, ks)

    # Project back onto forward and turn using the original direction.
    scale_factor = scaled_mag / magnitude
    return fwd * scale_factor, turn * scale_factor


class ArcadeDrive(commands2.Command):
    def __init__(
        self,
        drive: Drivetrain,
        forward: typing.Callable[[], float],
        rotation: typing.Callable[[], float],
    ) -> None:
        """Creates a new ArcadeDrive. This command will drive your robot according to the speed supplier
        lambdas. This command does not terminate.

        :param drivetrain:  The drivetrain subsystem on which this command will run
        :param forward:     Callable supplier of forward/backward speed
        :param rotation:    Callable supplier of rotational speed
        """
        super().__init__()

        self.drive = drive
        self.forward = forward
        self.rotation = rotation

        self.addRequirements(self.drive)

    def execute(self) -> None:
        fwd, rot = feedforward(self.forward(), self.rotation())
        self.drive.arcadeDrive(fwd, rot)
