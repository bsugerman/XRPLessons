import wpilib
from commands2 import Command, ScheduleCommand, cmd

from subsystems.arm import Arm
from subsystems.drivetrain import Drivetrain

WAG_CENTER_DEGREES = 90
WAG_SWING_DEGREES = 20


def wagTail(arm: Arm) -> Command:
    """Make three trips from one side to the other, then return to center."""
    steps = []
    for _ in range(3):
        steps.extend([
            cmd.runOnce(lambda: arm.setAngle(WAG_CENTER_DEGREES - WAG_SWING_DEGREES), arm),
            cmd.waitSeconds(0.2),
            cmd.runOnce(lambda: arm.setAngle(WAG_CENTER_DEGREES + WAG_SWING_DEGREES), arm),
            cmd.waitSeconds(0.2),
        ])
    return (
        cmd.sequence(*steps)
        .until(lambda: not wpilib.DriverStation.isTeleopEnabled())
        .finallyDo(lambda interrupted: arm.setAngle(WAG_CENTER_DEGREES))
    )


def watchBumper(drivetrain: Drivetrain, wag: Command) -> Command:
    # Read the drivetrain without requiring it: ArcadeDrive still runs.
    cycle = cmd.sequence(
        cmd.waitUntil(lambda: drivetrain.forwardLimit < 0.0),
        cmd.waitUntil(drivetrain.isBumperSettled),
        ScheduleCommand(wag),
    )
    return cycle.repeatedly()
