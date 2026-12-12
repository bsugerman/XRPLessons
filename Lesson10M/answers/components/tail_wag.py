from magicbot import StateMachine, state, timed_state

from components.arm import ARM_CENTER_DEGREES, Arm

SWING_DEGREES = 20
PAUSE_SECONDS = 0.2


class TailWag(StateMachine):
    arm: Arm

    def on_enable(self) -> None:
        # Start fresh even if the Driver Station switches modes directly.
        self.done()

    def startWag(self) -> None:
        """Start one wag routine if there isn't already one running."""
        if not self.is_executing:
            self.wagsRemaining = 3
            self.engage()

    @timed_state(duration=PAUSE_SECONDS, first=True, next_state="swing_right",
                 must_finish=True)
    def swing_left(self) -> None:
        self.arm.setAngle(ARM_CENTER_DEGREES - SWING_DEGREES)

    @timed_state(duration=PAUSE_SECONDS, next_state="count_wag", must_finish=True)
    def swing_right(self) -> None:
        self.arm.setAngle(ARM_CENTER_DEGREES + SWING_DEGREES)

    @state(must_finish=True)
    def count_wag(self) -> None:
        self.wagsRemaining -= 1
        if self.wagsRemaining > 0:
            self.next_state("swing_left")
        else:
            self.done()

    def done(self) -> None:
        super().done()
        self.arm.setAngle(ARM_CENTER_DEGREES)
