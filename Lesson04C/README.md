# Lesson 04C: Adding new functions and command-based instruction to the XRP robot

Try driving the XRP eight inches forward, then turning exactly 90°.
Now do it three more times. Did you end up where you started, or did your
square turn into a very ambitious parallelogram?

Today we’ll teach the robot those moves so one button can start the whole
route. We’ll use an **encoder** (a sensor that counts wheel motion) to
measure the straight part and a **gyro** (a sensor that tracks rotation) to
measure the turn. The robot still has to stop and check its work every
step of the way.

This is straight out of Gene Panov's lessons. Please watch the video
at https://www.youtube.com/watch?v=IMcCfoPA8P4

In the video, Dr. Panov calls the controller `j0`, short for “joystick
zero.” I call it `self.controller` here so you can tell what it is at a
glance. It still uses Driver Station port 0.

You don't need to download his code from github, it is already in this
directory's folder, as well as everything he says to add in the
answers/` directory. `

## The file structure has changed again!

We are continuing with the commands-style codebase, and now Gene 
has added a LOT of functionality that he will discuss in this and the
next lesson. 

* `subsystems/drivetrain.py`
  * class `Drivetrain(commands2.Subsystem)`
* `subsystems/arm.py`
  * `Arm(commands2.Subsystem)`
* `subsystems/stopwatch.py`
  * `Stopwatch(commands2.Subsystem)`
* `commands/arcadedrive.py`
  * `ArcadeDrive(commands2.Command)`: default teleop drive command
* `commands/drivedistance.py`
  * `DriveDistance(commands2.Command)`: custom command to drive a certain dist* `commands/rotateangle.py`
  * `RotateAngle(commands2.Command)`: custom command to rotate a certain distance

## An important note from Dr. Panov: the minimum required for a `command`

In your `commandsv2.Command` class, you must have the following functions defined:

* `initialize()`: when the command starts, this is what your robot must do.
* `execute()`: what should the robot do while the command is in progress?
* `end()`: what should the robot do when the command is finished?
* `isFinished()`: when do you consider the command to be finished?

# Further exercises

You might note that in the `RobotContainer` class, we made sequential
commands by connecting them with `Command1.andThen(Command2)`, like here:
```
        # 5. Connecting commands together: making a half square
        forward8inches1 = DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain)
        right90degrees1 = RotateAngle(speed=0.5, degrees=90, drivetrain=self.drivetrain)
        forward8inches2 = DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain)
        right90degrees2 = RotateAngle(speed=0.5, degrees=90, drivetrain=self.drivetrain)
        half_square = forward8inches1.andThen(right90degrees1).andThen(forward8inches2).andThen(right90degrees2)
        self.controller.povDown().onTrue(half_square)
```

Can we be honest for a minute? That works fine for prototyping something
quickly but it is ugly code, especially if you decide to change the order.
WPILib has four built-in classes to run commands either in a sequence
or in parallel. 

| Composition | What it does | `commands2.cmd` factory |
|---|---|---|
| `SequentialCommandGroup` | Runs commands one after another. Finishes when the last command finishes. | `cmd.sequence(...)` |
| `ParallelCommandGroup` | Runs all commands at the same time. Finishes when **all** of them finish. | `cmd.parallel(...)` |
| `ParallelRaceGroup` | Runs all commands at the same time. Finishes as soon as the **first** one finishes, cancelling the rest. | `cmd.race(...)` |
| `ParallelDeadlineGroup` | Runs all commands at the same time, but one is the deadline. Finishes when the **deadline** command finishes, cancelling the rest. | `cmd.deadline(deadline, ...)` |


What we want here is `SequentialCommandGroup`. That `half_square` command
can actually be written a few different ways:

Define each function and then put them together at the end:
```
        forward8inches = DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain)
        right90degrees = RotateAngle(speed=0.5, degrees=90, drivetrain=self.drivetrain)
        half_square = commands2.SequentialCommandGroup(
	    forward8inches,
	    right90degrees,
	    forward8inches,
	    right90degrees)
        self.controller.povDown().onTrue(half_square)
```

That method is convenient because you might need to use each individual
command later. Notice we didn't need to make multiple copies of each
command (i.e. forward8inches1, forward8inches2).

Define each function on a separate line of the `CommandGroup` in realtime:
```
	half_square = commands2.SequentialCommandGroup(
	    DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain),
	    RotateAngle(speed=0.5, degrees=90, drivetrain=self.drivetrain),
	    DriveDistance(speed=0.7, inches=8, drivetrain=self.drivetrain),
	    RotateAngle(speed=0.5, degrees=90, drivetrain=self.drivetrain),
	)			
	self.controller.povDown().onTrue(half_square)
```

Try making this change in `robotcontainer.py` and see if it works.

You can also import the `cmd` from `commands2`, which is a collection of
shorthand builders. `cmd.sequence(...)` returns a `SequentialCommandGroup`:
```
from commands import cmd

half_square = cmd.sequence(
    forward8inches,
    right90degrees,
    forward8inches,
    right90degrees
    )
```

Try this out in `robotcontainer.py` instead of the `SequentialCommandGroup`.

In the `Commands` framework, it's an even better idea to put the
`halfsquare` command into the `commands/` folder, so that you only need
to import it and call it with one line in the `RobotContainer` class:

Make a new file `commands/squares.py`:
```
import commands2

from commands.drivedistance import DriveDistance
from commands.rotateangle import RotateAngle
from subsystems.drivetrain import Drivetrain


class HalfSquare(commands2.SequentialCommandGroup):
    """Drive forward, turn right 90, drive forward, turn right 90."""

    def __init__(self, drivetrain: Drivetrain) -> None:
        super().__init__(
            DriveDistance(speed=0.7, inches=8, drivetrain=drivetrain),
            RotateAngle(speed=0.5, degrees=90, drivetrain=drivetrain),
            DriveDistance(speed=0.7, inches=8, drivetrain=drivetrain),
            RotateAngle(speed=0.5, degrees=90, drivetrain=drivetrain),
        )
```

Then the "wiring" in the `RobotContainer` just requires that you
import the file:
```
from commands import squares
```
and then binding the button is just one line:
```
self.controller.povDown().onTrue(squares.HalfSquare(self.drivetrain))
```

Go ahead and make that new file and try this out. 

One last step, and I saved the best for last: We can make this even
easier, since it's really silly to have to write the same commands
multiple times instead of just using a `for` loop. The `addCommands()`
lets you do that:

```
class HalfSquare(commands2.SequentialCommandGroup):
    """Drive forward, turn right 90, drive forward, turn right 90."""

    def __init__(self, drivetrain: Drivetrain) -> None:
        super().__init__()
	    for i in range(2):
	        self.addCommands(
		    DriveDistance(speed=0.7, inches=8, drivetrain=drivetrain),
            	    RotateAngle(speed=0.5, degrees=90, drivetrain=drivetrain),
		)
        )
```

And now we can easily create a `FullSquare` command by repeating
that loop 4 times instead of 2. So try these in the `squares.py`
file and update the call in `RobotContainer` to use the FullSquare
command too. 
