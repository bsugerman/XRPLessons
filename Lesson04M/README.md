# Lesson 04M: Adding new functions and MagicBot-based instruction to the XRP robot

Try driving the XRP eight inches forward, then turning exactly 90°.
Now do it three more times. Did you end up where you started, or did your
square turn into a very ambitious parallelogram?

Today we’ll teach the robot those moves so one button can start the whole
route. We’ll use an **encoder** (a sensor that counts wheel motion) to
measure the straight part and a **gyro** (a sensor that tracks rotation) to
measure the turn. The robot still has to stop and check its work every
step of the way.

This is the MagicBot version of Gene Panov's lesson 3. Please watch the video
at https://www.youtube.com/watch?v=IMcCfoPA8P4

In the video, Dr. Panov calls the gamepad `j0`, short for “joystick
zero.” Here it’s called `self.gamepad` and still uses Driver Station port 0.

You can't download his code since it is written for `CommandsV2`. I
went ahead and converted it to MagicBot so you can try to achieve the
same code changes that he does.  After you watch his full video (or
during), come back here and the text below should help. The finished
drive code for you to check if you get stuck is in the `answers/`
directory. `

## Try the starter

From `Lesson04M/`, install the packages if you haven’t already, then run:

```
python -m pip install -r requirements.txt
python -m robotpy sim --xrp
```

If you use an Xbox
controller on Driver Station port 0 (as in the Commands lesson) then here
is a table of what each button does now (with your starter code), and what
it will do at the end of the lesson.

| Control | Starter | [Finished answer](answers/) |
|---|---|---|
| Left stick | Drive and steer | Same |
| X | Raise the arm while held; lower it on release | Same |
| Y | Drive forward 10 in (`0.254 m`) | Same |
| A | Your exercise | Drive backward 10 in |
| B | Your exercise | Set the arm halfway up (`45°`) |
| Right bumper | Turn right 45°; give up after 5 seconds | Same |
| Left bumper | Your exercise | Turn left 45°; give up after 3 seconds |
| D-pad down | Drive two sides and make two turns | Drive the full square |
| D-pad right | — | Drive the half square |
| D-pad up | Cancel a drive action and reset the dashboard position | Same |

Press Y once and let go. The XRP should finish the move without you
holding the button. If a close obstacle stops the XRP, the straight move
gives up after 3 seconds. It won’t just sit there trying all afternoon.

In the **Commands** version, `RobotContainer` made the subsystems and
the subsystems created their hardware. For **MagicBot**,
`createObjects()` in `robot.py` creates the hardware. The type hints
tell MagicBot which components to create, and each component asks for
the hardware it needs by name. That’s the same setup you saw in Lesson
03. In this starter code `robot.py` has one more injection at the very
beginning: a new `DriveActions` component, which will ask the
drivetrain to move instead of us talking to the motors itself. An
example of its usage may help:

## 1. A button press is a question we ask each loop

In the **Commands** version, `RobotContainer` had bindings like
`self.gamepad.y().onTrue(forward10inches)`. The scheduler saw the press and
started the command. Here, `teleopPeriodic()` in `robot.py`
checks the controller itself:

```
if self.gamepad.getYButtonPressed():
    self.driveActions.driveDistance(TEN_INCHES_M, 0.9)
```

`getYButtonPressed()` answers “Was Y just pressed?” rather than “Is Y
still down?” That difference matters. If we started the action again on
every loop, we’d save a new starting position over and over. It’d be like
moving the starting line every time the robot took a step.

The D-pad uses `getPOV()`: up is `0`, right is `90`, down is `180`, and
no direction is `-1`. We save the previous reading so a held direction
starts its action just once.

In the **Commands** version, `InstantCommand` handled X press and release.
Here, we give the arm component an angle directly:

```
if self.gamepad.getXButtonPressed():
    self.arm.setAngle(90)
if self.gamepad.getXButtonReleased():
    self.arm.setAngle(0)
```

The arm component `components/arm.py` remembers that angle in degrees.
Its `execute()` method converts to radians (the units the XRP servo
expects). Try adding `getBButtonPressed()` and asking for `45` degrees.
Should it stay there when you let go of B? You get to decide by either
adding or leaving out a release check.

## 2. A drive action is a state that runs a little bit at a time

In the **Commands** version, `DriveDistance` and `RotateAngle` split
the work into `initialize()`, `execute()`, `isFinished()`, and
`end()`.  Here, the `DriveActions` in components/drive_actions.py uses
MagicBot’s `StateMachine`. Remember, a **state** is a named step of
the job, like “drive this leg” or “turn this corner.” MagicBot calls
that step on each loop, giving it a chance to read the sensors and
decide what to do next. We put all the driving actions we think we might
need into `DriveActions` so that we can perform those whenever we want
as defined in `robot.py`. 

Let's work through a simple example to drive forward 10 inches with
speed 0.9. In `components/drive_action.py` we would need just this
code:

```
from magicbot import StateMachine, state
from components.drivetrain import Drivetrain

class DriveActions(StateMachine):
    drivetrain: Drivetrain

    def driveDistance(self, inches: float, speed: float) -> None:
        self.distanceInches = inches
        self.speed = speed
        self.engage("drive", force=True)

    @state(first=True, must_finish=True) # our state machine to drive a distance
    def drive(self, initial_call: bool, state_tm: float) -> None:
        if initial_call:
            self.startDistance = self.drivetrain.getAverageDistanceInch()
        traveled = self.drivetrain.getAverageDistanceInch() - self.startDistance
        if abs(traveled) >= abs(self.distanceInches):
            self.done()
        else:
            self.drivetrain.arcadeDrive(self.speed, 0.0)
```

and to run it with button Y in `robot.py`, we would put in `teleopPeriodic`,
we have to add this:

```
      if self.gamepad.getYButtonPressed():
	 self.driveActions.driveDistance(10,0.9)
```

This table shows some differences between the code above and the `Commands`
method to move the robot with a button press. 

| In Commands | Here in MagicBot |
|---|---|
| Schedule a command | `engage()` starts the state machine. Here `force=True` lets a fresh button press replace an unfinished action. |
| `initialize()` saves where the move started | `initial_call` is true on the first call to a state, so we save the sensor reading there. |
| `execute()` and `isFinished()` run while the command is active | The state machine is decorated with `@state()`, checks the sensor, and requests motion if there’s still work to do. |
| `end()` stops the robot | `done()` ends the action. As in Lesson 03, `will_reset_to(0.0)` clears the drivetrain request at the end of each loop. If no one asks for motion next time, it gets zero. |

Notice that we defined the function `driveDistance`, which we will
call, and also defined its state machine (decorated with `@state()`)
that would actually make the action happen. The `self.engage(<state-name>)` 
dictates which of the state machines to use, as there could be many
different ones defined in one file.

What is our simple `drive` state machine doing? On its first call, it saves
the average of the encoder readings to know where it is starting. then as
it runs, it figures out how far it has gone by comparing the current
encoder readings to that initial value. If it has traveled too far, it
stops by issuing `done()`, otherwise it uses the `arcadeDrive` as we'd expect. 

In the `drive()` function above, you'll see first of all that it is decoraded
with `@state` to make it a state machine. On the first call it saves
the average of the two encoder readings. Each time through the state,
it subtracts that starting reading from the new one to see how far it
has traveled. 

Suppose the robot has already traveled a meter when you press Y. It isn’t
supposed to stop as soon as it sees `1.0 > 0.254`. It should drive
**another** `0.254 m`. That subtraction tells us how far this particular
move has gone. We use `abs()` to check the size of the movement even
when it’s negative for reverse. The direction the robot is *asked* to
travel comes from the sign of the target distance.

Now go into the file `components/drive_actions.py` and try making the "A"
A button move the robot 10 inches backwards at speed 0.7 just after the
definition for the "Y" button. Call
`self.driveActions.driveDistance(-TEN_INCHES_M, 0.7)`. The minus sign
says which way to drive; `0.7` says how much effort to use. That’s a
fraction of motor effort, not a speed of `0.7 m/s`.

### A critical lesson on injection

Open up `robot.py` and look at where `MyRobot` is defined. It looks like
this:

```
class MyRobot(magicbot.MagicRobot):
    """MagicBot creates these components and gives them their hardware."""

    # DriveActions writes its request before Drivetrain.execute() reads it.     
    driveActions: DriveActions
    drivetrain: Drivetrain
    arm: Arm
```

You see the order of the injections? They matter. If you put `driveActions`
last, then none of the buttons that ask the robot to move will work. Why?
Because if you inject `drivetrain` first, then MagicBot will always
run `Drivetrain.execute()` before `DriveActions` can request movement.
So you have to put injections in the order in which MagicBot should process
them. As a quick test, move `driveActions: DriveActions` to after `arm`
and try running your robot (`python -m robotpy sim --xrp`). Put the
robot in teleoperated model; the joystick moves the robot but the "Y"
button doesn't do anything. 


### Who gets the steering wheel?

In the **Commands** version, `addRequirements(drivetrain)` let the
scheduler interrupt the default arcade-drive command while a move ran.
Here, `teleopPeriodic()` only sends stick requests if
`self.driveActions.is_executing` is false and it didn’t just start an
action. The type hint for `driveActions` comes before `drivetrain` in
`MyRobot`: that lets the action write its request before the drivetrain
uses it in `execute()`.

The state has `must_finish=True`, so a momentary button press can start a
move that takes many loops. That doesn’t make the action uninterruptible.
Try tapping D-pad up mid-move: `done()` cancels the action before resetting
the encoder and gyro readings it was using as a reference.

### Turn a corner instead of driving a leg

`turn_corner()` does nearly the same thing, except it saves the gyro
reading and checks how far the robot has turned since then. Try adding a
left-bumper branch that calls `rotateAngle(-45, 0.6, timeout=3.0)`. With
this interface, positive degrees ask for a right turn and negative degrees
ask for a left turn. The code converts the target from degrees to radians
to compare it with the RobotPy XRP gyro. The `z-heading` dashboard value
is still in degrees.

In the **Commands** version, `.withTimeout(5)` wrapped the turn command.
Here, MagicBot gives the state `state_tm`, the seconds since that step
started. `turn_corner()` calls `done()` when that time reaches the
requested timeout. Try a very short timeout once. Does the robot stop
before it makes the whole turn?

The starter uses the Lesson 03 drivetrain component. It checks the front
rangefinder before writing to the motors, whichever action asks it to
drive. The drivetrain still uses normalized effort and a fixed effort for
each move. If the robot coasts past its mark or doesn’t quite close the
square, that’s something to observe, not a math problem you did wrong.

## 3. A square is a drive–turn recipe on repeat

In the **Commands** version, `.andThen()` or a `SequentialCommandGroup`
listed all the moves up front. Here, the state machine runs one leg,
then uses `next_state("turn_corner")` to switch jobs on the next loop.
After the turn it checks how many turns are still left. If more are
needed, it subtracts one and calls `next_state("drive_leg")`; otherwise,
it calls `done()`.

```
drive_leg → turn_corner
    ↑            │
    └────────────┘  if more sides remain
                 └─ done, if that was the last one
```

Why not put `drive_leg()` and `turn_corner()` inside a Python `for` loop?
A normal `for` loop would try to run all its steps right now, before the
robot had time to move and get a new encoder reading. Changing states
lets MagicBot keep calling `execute()` and checking the sensors between
decisions.

In `robot.py`, change the D-pad down call from `driveSquare(2)` to
`driveSquare(4)`. Can you keep the half square on another button? The
answer gives it D-pad right (`90`). Both call the same two states; only
the number of repetitions changes. Each side is eight inches
(`0.2032 m`).

### Try the same route in autonomous

In the **Commands** version, autonomous starts a command returned by
`getAutonomousCommand()`. Here, MagicBot lists
[`autonomous/square.py`](autonomous/square.py) in its chooser under
`MODE_NAME`. Select **Half Square** in the starter (or **Full Square** in
the answer). The default **Drive Forward** mode from Lesson 03 is still
available.

The autonomous state calls `self.driveActions.driveSquare(2)` once on
`initial_call`, then waits for the action to finish. It uses exactly the
same component the D-pad uses. Try changing it to `4` and changing
`MODE_NAME` to match. If the route aborts because a leg times out,
autonomous ends rather than drawing the rest of the square from the
wrong spot.

## Check your work

To run the finished project from `Lesson04M/`:

```
cd answers
python -m robotpy sim --xrp
```

On the XRP, mark the starting position with tape. Try a single drive,
a single turn, and then the square. Compare the dashboard’s `x` and `y`
(meters) and `z-heading` (degrees). Does a four-sided route get closer to
your mark than you did with the joystick?

In simulation without the XRP, the simulated wheels don’t turn the
encoders by themselves. Set analog input 2 to `0.50 V` so the rangefinder
reads `0.40 m` and allows forward motion. To test a state change, fake
the sensor reading the state is waiting for: move both encoder counts
for a straight leg or change the gyro’s `angle_z` for a turn. Wiggle the
stick during a move, too. The move should keep control until it finishes,
and then the stick should work again.
