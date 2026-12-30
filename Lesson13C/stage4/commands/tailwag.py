import wpilib
from commands2 import Command, ScheduleCommand, cmd

from subsystems.arm import Arm
from subsystems.drivetrain import Drivetrain
import constants as k

def singleWag(arm: Arm) -> Command:
    """Move to one side, then the other."""
    left = k.WAG_CENTER_DEGREES - k.WAG_SWING_DEGREES
    right = k.WAG_CENTER_DEGREES + k.WAG_SWING_DEGREES
    return cmd.sequence(
        cmd.runOnce(lambda: arm.setAngle(left), arm),
        cmd.waitSeconds(0.2),
        cmd.runOnce(lambda: arm.setAngle(right), arm),
        cmd.waitSeconds(0.2),
    )


def threeWags(arm: Arm) -> Command:
    """Wag three times, then return to center even if interrupted."""
    wags = cmd.sequence(singleWag(arm), singleWag(arm), singleWag(arm))
    # could also do:
    #  wags = cmd.sequence(*[singleWag(arm) for _ in range(3)])
    # need the 'star' there to say "use everything in this list without the list"
    return (
        wags
        .until(lambda: not wpilib.DriverStation.isTeleopEnabled())
        .finallyDo(lambda interrupted: arm.setAngle(k.WAG_CENTER_DEGREES))
    )


def watchBumper(drivetrain: Drivetrain, wag: Command) -> Command:
    # Read the drivetrain without requiring it: ArcadeDrive still runs.
    cycle = cmd.sequence(
        cmd.waitUntil(lambda: drivetrain.forwardLimit < 0.0),
        cmd.waitUntil(drivetrain.isBumperSettled),
        ScheduleCommand(wag),
    )
    return cycle.repeatedly()

