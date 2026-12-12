import math

import xrp


ARM_CENTER_DEGREES = 90


class Arm:
    armServo: xrp.XRPServo

    def setup(self) -> None:
        self.setAngle(ARM_CENTER_DEGREES)

    def setAngle(self, degrees: float) -> None:
        """Request an absolute servo angle in degrees."""
        self.angle = math.radians(degrees)

    def execute(self) -> None:
        self.armServo.setAngle(self.angle)

    def on_disable(self) -> None:
        # execute() does not run while disabled.
        self.setAngle(ARM_CENTER_DEGREES)
        self.execute()
