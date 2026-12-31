# Lesson 10C: Good robot! Wag your tail

In [Lesson 09, Stage 2](../Lesson09C/stage2/), your XRP backed away from
cardboard on its own. Now give it a way to say “I did it!” Once the bumper
has asked it to back up and the distance is within tolerance, the servo arm
will wag three times and return to center. Leaving the cardboard there
doesn’t earn an encore. You can also press **A** on the Xbox controller to
ask for the exact same trick. One trick, two ways to ask. This dog is
already better at taking instructions than mine.

The starter is the completed Lesson 09 Stage 2 drive with the servo and a
bumper status method added. Start it from `Lesson10C/` with
`python -m robotpy sim --xrp`. The [finished answer](answers/) runs with the
same command from `Lesson10C/answers/`.

## 1. Teach the arm one trick

We’re reusing `Arm` from Lesson 04C and 06C: `arm.setAngle(degrees)`
asks for a servo position in degrees. The Lesson 10 copy converts to
radians for RobotPy’s `XRPServo.setAngle()`. The **command** decides
what a wag looks like: center is 90°, so 20° to either side means 70°
and 110°.

Let's first create a file `commands/tailwag.py`. In it, we need to
write a function that will do a single tail wag. The function below
accomplishes that by using a `Command` sequence within a normal python
function. That's very different from writing a `Command` class.  It's
important to see two ways to achieve the same goal. What happens
internally is that the function is actually defining a `Command`
sequence, which is sent back in the `return` statement. This isn't a
function to do something right now, but instructions that will run
when the scheduler runs them.

```python
import wpilib
from commands2 import Command, cmd
from subsystems.arm import Arm

WAG_CENTER_DEGREES = 90
WAG_SWING_DEGREES = 20

def singleWag(arm: Arm) -> Command:
    left = WAG_CENTER_DEGREES - WAG_SWING_DEGREES
    right = WAG_CENTER_DEGREES + WAG_SWING_DEGREES
    return cmd.sequence(
        cmd.runOnce(lambda: arm.setAngle(left), arm),
        cmd.waitSeconds(0.2),
        cmd.runOnce(lambda: arm.setAngle(right), arm),
        cmd.waitSeconds(0.2),
    )
```

In the definition line, do we really need the `: Arm` and `-> Command`
phrasing? No. These are **type hints**: they tell readers what goes in
and what comes out. What about the `cmd` operations? 

1. `cmd.runOnce()` sets the first angle once. `lambda: arm.setAngle(left)`
   means “here's something to call later.” Writing `arm.setAngle(left)`
   without the `lambda` would move the servo while building the command.
   The second argument, `arm`, tells the scheduler this action needs
   exclusive control of the arm.
2. `cmd.waitSeconds(0.2)` gives the servo time to move. The scheduler can
   still run the drivetrain while this command waits.
3. The next two commands move to the other side and wait again.

Now let's add a `threeWags()` function below `singleWag()`. A sequence
can contain other sequences, like a playlist made of three short
songs, so we can start with that sequence of single wags. However, it's
a good idea to add a few things on to that sequence:

```
def threeWags(arm: Arm) -> Command:
    wags = cmd.sequence(singleWag(arm), singleWag(arm), singleWag(arm))
    return (
        wags
        .until(lambda: not wpilib.DriverStation.isTeleopEnabled())
        .finallyDo(lambda interrupted: arm.setAngle(WAG_CENTER_DEGREES))
    )
```

Why the `until` and `finallyDo` commands? Each one 
wraps the 3-wag sequence with extra behavior to help edge cases of
possibly ending early. 

- **`.until(...)`** checks a condition as the command runs. Here, `not`
  flips the teleop check: the condition becomes true if the robot is
  disabled or leaves teleop. That ends the sequence early. If teleop
  stays enabled, the sequence can still finish normally after three wags.
- **`.finallyDo(...)`** runs cleanup when the command ends. WPILib
  passes in `interrupted`, a true-or-false value indicating whether the
  command was interrupted. We accept that argument even though we don't
  need it: in either case we ask the arm to return to center. A centering
  step at the end of the sequence could get skipped if the wag is canceled
  halfway through. Nobody wants a dog stuck mid-wag.

### More ways to combine commands

In Lessons 04C and 05C, you saw `.andThen()`: do one command, then do
the next. You just met two more built-in methods: `.until()` stops a
command when a condition becomes true, and `.finallyDo()` runs cleanup
when the command ends. These methods work on a single command or on a
whole sequence. Here are a few more to keep handy. No need to memorize them!

| Method | What it does |
|---|---|
| `.beforeStarting(action)` | Does something first, like resetting an encoder. |
| `.withTimeout(2.0)` | Stops the command after two seconds if it hasn't finished yet. |
| `.onlyIf(condition)` / `.unless(condition)` | Checks the condition once at the start to decide whether to run the command. |
| `.onlyWhile(condition)` | Keeps going while the condition is true. `.until()` does the opposite: it stops when its condition becomes true. |
| `.repeatedly()` | Starts the command over whenever it finishes, until it's canceled. We'll use this for the bumper watcher below. |
| `.alongWith(other)` | Runs both commands together and waits for both to finish. |
| `.raceWith(other)` | Runs both together. The first to finish wins, and the other is interrupted. |
| `.deadlineFor(other)` | Runs both together. The command before the dot decides when the group ends, even if the other command is still running. |

There are builders for groups, too: `cmd.sequence(a, b, c)` runs commands
in order as you saw above. `cmd.parallel(a, b)` runs them together and waits for both,
and `cmd.race(a, b)` stops the group as soon as one finishes. For three
wags in a row, `cmd.sequence()` reads like a list of steps and works best here.

## 2. Give the same trick two doorbells

Think of `threeWags()` as the recipe for the trick. The controller button
and the distance sensor are two doorbells: either can ask the scheduler
to run that recipe. Neither needs its own copy of the moves. Let's make
it possible for a joystick button to wag the tail too, but without having
to write any new commands or subsystems. 
 
Add these imports into the top of `robotcontainer.py`, and then the rest after
`setDefaultCommand(drive)`:


```
from commands2.button import Trigger
from commands2 import ScheduleCommand, cmd
from commands.tailwag import threeWags

wag = threeWags(self.arm)
cycle = cmd.sequence(
    cmd.waitUntil(lambda: self.drivetrain.forwardLimit < 0.0),
    cmd.waitUntil(self.drivetrain.isBumperSettled),
    ScheduleCommand(wag),
)
teleop = Trigger(wpilib.DriverStation.isTeleopEnabled)
teleop.whileTrue(cycle.repeatedly())
(teleop & self.gamepad.a()).onTrue(wag)
```

Read the automatic sequence as **first ask to back up, then get close
enough to the goal, then ask for a wag**. The `waitUntil()` steps only continue
when their conditions are true. They don't drive the wheels; Lesson
08's bumper still does that work.
`forwardLimit` is the bumper’s signed limit in meters per second. A negative
limit means the bumper requested retreat. `isBumperSettled()` tells you
whether the latest usable reading passed the PID controller's
`atSetpoint()` check: roughly 20 cm away, give or take 4 cm. Starting
in that band doesn't count, because the sequence is still at the first wait.

Notice the difference between `self.drivetrain.isBumperSettled` and
`self.drivetrain.isBumperSettled()`. Without parentheses, you're handing
`waitUntil()` a method/function it can call each loop. With parentheses, you'd
check the distance immediately and hand it a single true-or-false answer.

Why `Trigger`? A `Trigger` watches a condition. Here, `whileTrue()`
starts the watcher when teleop is enabled and cancels the watcher when
teleop ends. `ScheduleCommand(wag)` asks the scheduler to start the
same command that the Xbox **A** button starts. The `&` means
**both**: teleop has to be enabled and A has to be down. `onTrue()`
reacts when that combined condition changes from false to true. Try
holding A: one wag, no matter how convincingly you keep pressing.  If
either route asks for a wag while one is already running, the
scheduler doesn't restart it or queue another.

`whileTrue()` doesn't restart a command that finishes while its condition
is still true. That's why we wrap the watcher with `repeatedly()`: it
sends the watcher back to the **first wait** after it asks for a wag.
Staying in tolerance won't trigger another, because the watcher needs
to see the bumper ask for reverse again.

There are two kinds of requirements here. The waits are **conditions** that
must happen in order. Passing `arm` to `runOnce()` declares a **subsystem
requirement**: only the wag owns the arm, and only while it's running. The
watcher can read the drivetrain without owning it, so the joystick and
bumper keep working throughout.

## 3. Try it with cardboard

Keep the joystick centered. Watch `distance` on the dashboard:

| What the sensor sees | What should happen |
|---|---|
| Cardboard starts at 20 cm | No wag. The robot hasn’t had to retreat. |
| Cardboard gets to 15 cm | The drivetrain asks to back up. The arm waits. |
| Reading reaches 20 cm again | The arm wags three times and centers. |
| Reading stays at 20 cm | No repeat. Bring the cardboard close again to start a new cycle. |
| Press and hold Xbox A in teleop | One wag, even without cardboard. Release and press again for another. |
| Press A during an automatic wag | The wag already in progress finishes as usual. The XRP does not grow a second tail. |
| Disable halfway through a wag | The command ends and asks the servo to return to center. |

Pro note: if you are using desktop simulation only and don't have the
actual robot in hand, then you can set analog input 2
to `0.1875 V` for 15 cm, then `0.25 V` for 20 cm. Simulations can't move
an obstacle, but you can change the readings yourself.
