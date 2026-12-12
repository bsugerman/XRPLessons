# Lesson 10M: Good robot! Wag your tail

In [Lesson 09M, Stage 2](../Lesson09M/stage2/), the XRP could back away
from cardboard all by itself. Now let's give it a victory dance. After
the bumper asks the robot to back away and the distance is close enough
to its goal, the arm wags three times. Press **A** on the Xbox controller
and you get the same trick, no cardboard required.

This is the MagicBot twin of [Lesson 10C](../Lesson10C/). The starter keeps
the completed Lesson 09M drive and adds the arm on **Servo 1**. Run
`python -m robotpy sim --xrp` from `Lesson10M/`. To try the finished trick,
run the same command from [`Lesson10M/answers/`](answers/). If you aren't
connected to an XRP, leave off `--xrp`.

## 1. Teach the arm one trick

The [`Arm` component](components/arm.py) already has `setAngle(degrees)`.
Center is 90°, so 20° to either side gives servo positions of 70° and
110°. Positive angles increase the servo position. `setAngle()` remembers
the request in radians, and `execute()` sends it to the servo. The arm
doesn't need to know that it has been cast as a dog.

**In CommandsV2**, `singleWag()` builds a sequence of moves and waits and
`threeWags()` plays it three times. **In MagicBot**, use a `StateMachine`,
like the one that drove the square in [Lesson 04M](../Lesson04M/). Each
state is one step, and MagicBot keeps running the rest of the robot
while that step is active.

Create `components/tail_wag.py` and use the [finished file](answers/components/tail_wag.py)
to check your work. Build it in this order:

| Step | What the state does |
|---|---|
| `swing_left` | Ask for 70°. Stay here for 0.2 seconds, then go to `swing_right`. |
| `swing_right` | Ask for 110°. Stay here for 0.2 seconds, then go to `count_wag`. |
| `count_wag` | Subtract one from `wagsRemaining`. If more wags are left, go back to `swing_left`. Otherwise call `done()`. |

Here's the first state. The line starting with `@` tells MagicBot how
to run the method immediately below it:

```python
@timed_state(duration=0.2, first=True, next_state="swing_right", must_finish=True)
def swing_left(self) -> None:
    self.arm.setAngle(70)
```

`first=True` marks where the trick begins. `must_finish=True` lets the
state keep running after a single button press; use it on all three
states. It doesn't prevent you from canceling with `done()`. The next
state also uses `@timed_state`. Use `@state` for `count_wag` because it
makes a decision right away instead of waiting.

Give `TailWag` an `arm: Arm` type hint so MagicBot hands it the arm.
Add `tailWag: TailWag` and its import to `robot.py`. Put the `tailWag`
type hint **before** `arm` so the state machine requests an angle before
`Arm.execute()` uses it that same loop.

In `startWag()`, check `not self.is_executing` before setting the counter
to `3` and calling `engage()`. That way another request can't restart an
active wag. **CommandsV2** used `.finallyDo()` to center the arm.
**MagicBot** calls `done()` when the state machine finishes or is stopped.
Write your own `done()` that first calls `super().done()` to clear the
state, then asks the arm for 90°. The arm's `on_disable()` also sends the
center request because `Arm.execute()` doesn't run in disabled mode.

## 2. Give the trick two doorbells

Start with the button. The starter already uses an `XboxController`.
In `teleopPeriodic()`, put this after `arcadeDrive()`:

```python
if self.controller.getAButtonPressed():
    self.tailWag.startWag()
```

**CommandsV2** used `.onTrue()` on a button trigger. **MagicBot** checks
`getAButtonPressed()` each loop: “Has A been pressed since I last
checked?” Holding A isn't the same as pressing it again. Try it.

Now make the bumper ring the same doorbell. **CommandsV2** used two
`waitUntil()` commands. **MagicBot** can remember the first event with a
boolean, a variable that holds `True` or `False`. Think of `sawRetreat`
as a sticky note that says “I saw the robot ask to back up.”

Set `self.sawRetreat = False` in `teleopInit()`. Add this method to
`MyRobot`:

```python
def checkBumper(self) -> bool:
    if self.drivetrain.forwardLimit < 0.0:
        self.sawRetreat = True
    elif self.sawRetreat and self.drivetrain.isBumperSettled():
        self.sawRetreat = False
        return True
    return False
```

A negative `forwardLimit` means the bumper asked for reverse, in meters
per second. `isBumperSettled()` tells you if the latest usable reading is
within the PID controller's tolerance (about 20 cm, give or take 4 cm).
The starter exposes that result so a zero or out-of-range reading won't
count as settled. When both conditions have happened in order, erase the
sticky note and report `True` just once. If you start within tolerance,
there's no sticky note to erase. No free victory laps.

Replace the button-only code with this:

```python
buttonPressed = self.controller.getAButtonPressed()
retreatFinished = self.checkBumper()
if buttonPressed or retreatFinished:
    self.tailWag.startWag()
```

Keep it **after** `arcadeDrive()`: that's when the bumper has calculated
this loop's result. MagicBot clears the bumper fields at the end of the
loop, so `sawRetreat` is what remembers an earlier retreat. Both inputs
are checked each loop, even if one is already true. `or` means either is
enough, and there's just one call to `startWag()`. A request during a wag
doesn't restart it or get saved for later.

## 3. Try it with cardboard

| Try this in teleop | What should happen |
|---|---|
| Start with the cardboard 20 cm away. | No wag yet. |
| Center the stick and bring the cardboard to 15 cm. | The XRP asks to back away. The arm waits. |
| Let the reading come back to 20 cm. | Three wags, then center. Staying there won't trigger another wag. |
| Press and hold A. | One routine, even without cardboard. |
| Press A during a wag, or steer while it wags. | No restart. The drivetrain still responds. |
| Disable mid-wag. | The routine stops and the code requests center. |

In simulation, set analog input 2 to `0.1875 V` for 15 cm, then `0.25 V`
for 20 cm. You'll have to change the reading yourself: the simulator
doesn't know where you put the cardboard.
