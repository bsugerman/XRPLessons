# Lesson 09C: Good robot! Wag your tail

In [Lesson 08, Stage 2](../Lesson08C/stage2/), your XRP backed away from
cardboard on its own. Now give it a way to say “I did it!” Once the bumper
has asked it to back up and the distance is within tolerance, the servo arm
will wag three times and return to center. Leaving the cardboard there
doesn’t earn an encore. You can also press **A** on the Xbox controller to
ask for the exact same trick. One trick, two ways to ask. This dog is
already better at taking instructions than mine.

The starter is the completed Lesson 08 Stage 2 drive with the servo and a
bumper status method added. Start it from `Lesson09C/` with
`python -m robotpy sim --xrp`. The [finished answer](answers/) runs with the
same command from `Lesson09C/answers/`.

## 1. Teach the arm one trick

The arm plugs into **Servo 1**. We’re reusing `Arm` from Lesson 07C:
`arm.setAngle(degrees)` asks for a servo position in degrees. The Lesson 09
copy converts to radians for RobotPy’s `XRPServo.setAngle()`. The arm
doesn't need to know it's playing a dog. The **command** decides what a
wag looks like: center is 90°, so 20° to either side means 70° and 110°.

In `commands/tailwag.py`, write a function `wagTail(arm)` that returns a
command. Start with one trip from −20° to +20°:

```python
from commands2 import cmd

def wagTail(arm):
    return cmd.sequence(
        cmd.runOnce(lambda: arm.setAngle(90 - 20), arm),
        cmd.waitSeconds(0.2),
        cmd.runOnce(lambda: arm.setAngle(90 + 20), arm),
        cmd.waitSeconds(0.2),
        cmd.runOnce(lambda: arm.setAngle(90), arm),
    )
```

Then build a list with three pairs of moves and waits before adding the
final centering step. The [answer](answers/commands/tailwag.py) uses a `for`
loop to build the list. The `lambda` saves the action for later, like
putting a chore on a list. `waitSeconds()` gives the servo time to move
without freezing the drivetrain or the rest of the robot.

## 2. Give the same trick two doorbells

Think of `wagTail()` as the recipe for the trick. The controller button
and the distance sensor are two doorbells: either can ask the scheduler
to run that recipe. Neither needs its own copy of the moves.

In `robotcontainer.py`, import `Trigger` from `commands2.button` and
`ScheduleCommand` and `cmd` from `commands2`. Add this after `setDefaultCommand(drive)`, and
import `wagTail` from your new command file:

```python
wag = wagTail(self.arm)
cycle = cmd.sequence(
    cmd.waitUntil(lambda: self.drivetrain.forwardLimit < 0.0),
    cmd.waitUntil(self.drivetrain.isBumperSettled),
    ScheduleCommand(wag),
)
teleop = Trigger(wpilib.DriverStation.isTeleopEnabled)
teleop.whileTrue(cycle.repeatedly())
(teleop & Trigger(self.joystick.getAButton)).onTrue(wag)
```

Read the automatic sequence as **first ask to back up, then get close
enough to the goal, then ask for a wag**. The `waitUntil()` steps move
on when their conditions are true. They don't drive the wheels; Lesson
08's bumper still does that work.
`forwardLimit` is the bumper’s signed limit in meters per second. A negative
limit means the bumper requested retreat. `isBumperSettled()` tells you
whether the latest usable reading passed the PID controller's
`atSetpoint()` check: roughly 20 cm away, give or take 4 cm. Starting
in that band doesn't count, because the sequence is still at the first wait.

The trigger starts watching when teleop is enabled and cancels the watcher
when teleop ends. `ScheduleCommand(wag)` asks the scheduler to start the
same command that the Xbox **A** button starts. The `&` means **both**:
teleop has to be enabled and A has to be down. `onTrue()` reacts when that
combined condition changes from false to true. Try holding A: one wag,
no matter how convincingly you keep pressing.
If either route asks for a wag while one is already running, the scheduler
doesn't restart it or queue another.

`repeatedly()` sends the watcher back to the **first wait** after it asks for
a wag, so staying in tolerance won't trigger another. The finished answer
also stops the wag when teleop ends and centers the arm with `finallyDo()`.

There are two kinds of requirements here. The waits are **conditions** that
must happen in order. Passing `arm` to `runOnce()` declares a **subsystem
requirement**: only the wag owns the arm, and only while it's running. The
watcher can read the drivetrain without owning it, so the joystick and
bumper keep working throughout.

## 3. Try it with cardboard

Keep the stick centered. Watch `distance` on the dashboard:

| What the sensor sees | What should happen |
|---|---|
| Cardboard starts at 20 cm | No wag. The robot hasn’t had to retreat. |
| Cardboard gets to 15 cm | The drivetrain asks to back up. The arm waits. |
| Reading reaches 20 cm again | The arm wags three times and centers. |
| Reading stays at 20 cm | No repeat. Bring the cardboard close again to start a new cycle. |
| Press and hold Xbox A in teleop | One wag, even without cardboard. Release and press again for another. |
| Press A during an automatic wag | The wag already in progress finishes as usual. The XRP does not grow a second tail. |
| Disable halfway through a wag | The command ends and asks the servo to return to center. |

In desktop simulation (`python -m robotpy sim`), set analog input 2
to `0.1875 V` for 15 cm, then `0.25 V` for 20 cm. Simulation won’t
move the cardboard for you, so change the reading yourself.
