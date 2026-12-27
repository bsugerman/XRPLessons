import commands2

from wpimath.geometry import Pose2d, Rotation2d

from subsystems.drivetrain import Drivetrain


class ResetXY(commands2.Command):
    def __init__(self, x_m: float, y_m: float, heading_rad: float, drivetrain: Drivetrain):
        """Reset to a pose in meters and counterclockwise radians."""
        super().__init__()
        self.drivetrain = drivetrain
        self.position = Pose2d(x_m, y_m, Rotation2d(heading_rad))
        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.drivetrain.resetOdometry(self.position)

    def isFinished(self) -> bool:
        return True
