# Lesson 10M: Good robot! Wag your tail

In [Lesson 09M, Stage 2](../Lesson09M/stage2/), your XRP backed away
 from cardboard on its own. Now give it a way to say “I did it!” Once
 the bumper has asked it to back up and the distance is within
 tolerance, the servo arm will wag three times and return to
 center. Leaving the cardboard there doesn’t earn an encore. You can
 also press **A** on the Xbox controller to ask for the exact same
 trick. One trick, two ways to ask. This dog is already better at
 taking instructions than mine.

This is the MagicBot twin of [Lesson 10C](../Lesson10C/).
The starter is the completed Lesson 09 Stage 2 drive with the servo and a
bumper status method added. Start it from `Lesson10M/` with
`python -m robotpy sim --xrp`. The [finished answer](answers/) runs with the
same command from `Lesson10M/answers/`.

## 1. Teach the arm one trick

The [`Arm` component](components/arm.py) already has `setAngle(degrees)`.
Center is 90°, so 20° to either side gives servo positions of 70° and
110°. Positive angles increase the servo position. `setAngle()` remembers
the request in radians, and `execute()` sends it to the servo. 

Let's first teach the arm one wag: go left, wait a bit, go right, and
wait again. In Lesson 10C we built that out of commands. Here we'll
use a MagicBot `StateMachine,` like the one that drove the square in
Lesson 04M. Each state is one step in the trick. While the arm waits,
the rest of the robot can keep running.

Create `components/tail_wag.py`. The table below shows what each state
should do. Use the finished file in `answers/` to check your work.


Create `components/tail_wag.py` and use the [finished file](answers/components/tail_wag.py)
to check your work. Build it in this order:

| Step | What the state does |
|---|---|
| `swing_left` | Ask for 70°. Stay here for 0.2 seconds, then go to `swing_right`. |
| `swing_right` | Ask for 110°. Stay here for 0.2 seconds, then go to `count_wag`. |
| `count_wag` | Subtract one from `wagsRemaining`. If more wags are left, go back to `swing_left`. Otherwise call `done()`. |

Here's the first state. The line starting with `@` tells MagicBot how
to run the method immediately below it:

```
@timed_state(duration=0.2, first=True, next_state="swing_right", must_finish=True)
def swing_left(self) -> None:
    self.arm.setAngle(70)
```

`first=True` tells MagicBot where to start. But why does the tail keep
moving after you let go of A? One press starts the routine, and
`must_finish=True` lets it continue without another press. Use it on all
three states. We can still call `done()` to stop the routine.

Use `@timed_state` for both swings because the arm needs time to
move. Use `@state` for `count_wag`: it just subtracts one and decides what
to do next. There's nothing to wait for.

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

```
if self.gamepad.getAButtonPressed():
    self.tailWag.startWag()
```

**CommandsV2** used `.onTrue()` on a button trigger. **MagicBot** checks
`getAButtonPressed()` each loop: “Has A been pressed since I last
checked?” Holding A isn't the same as pressing it again. Try it.

Now let's make the bumper ring the same doorbell. Why isn't "the cardboard is 20 cm away" enough to earn a wag? Because it might have started there. We only
want a wag if the bumper first asked the robot to back up.

Let's use the `sawRetreat`
as a sticky note. Set it to `True` when the bumper asks for reverse. Once distance is back within tolerance, erase the note and ask for a wag.

Set `self.sawRetreat = False` in `teleopInit()`. Add this method to
`MyRobot`:

```
def checkBumper(self) -> bool:
    if self.drivetrain.forwardLimit < 0.0:
        self.sawRetreat = True
    elif self.sawRetreat and self.drivetrain.isBumperSettled():
        self.sawRetreat = False
        return True
    return False
```

A negative `forwardLimit` means the bumper asked for
reverse. `isBumperSettled()` checks whether the latest usable reading
is within 4 cm of the 20-cm goal. A zero or out-of-range reading
doesn't count. Clearing `sawRetreat` before returning `True` means we
ask for just one wag per retreat. No free victory laps.

Replace the button-only code with this:

```
buttonPressed = self.gamepad.getAButtonPressed()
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
| Keep the joystick centered and bring the cardboard to 15 cm. | The XRP asks to back away. The arm waits. |
| Let the reading come back to 20 cm. | Three wags, then center. Staying there won't trigger another wag. |
| Press and hold A. | One routine, even without cardboard. |
| Press A while the tail is already wagging | The current wag routine finishes witout restarting |
| Steer while the tail is wagging | The drivetrain still responds. |
| Disable mid-wag. | The routine stops and the code requests center. |

