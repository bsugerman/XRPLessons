import math

import commands2
import xrp


class Arm(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()
        self.servo = xrp.XRPServo(4)  # XRP connector Servo 1
        self.setTailAngle(0)

    def setTailAngle(self, degrees: float) -> None:
        """Zero is straight ahead; positive increases the servo angle."""
        self.servo.setAngle(math.radians(90 + degrees))
