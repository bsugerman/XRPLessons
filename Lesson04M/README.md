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
| Y | Drive forward 10 in | Same |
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
    self.driveActions.driveDistance(speed=0.9, inches=TEN_INCHES)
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
motor effort 0.9. A simplified `components/drive_actions.py` would use this
code:

```
from magicbot import StateMachine, state
from components.drivetrain import Drivetrain

class DriveActions(StateMachine):
    drivetrain: Drivetrain

    def driveDistance(self, speed: float, inches: float) -> None:
        self.distanceInches = inches
        self.driveSpeed = speed
        self.engage("drive", force=True)

    @state(first=True, must_finish=True) # our state machine to drive a distance
    def drive(self, initial_call: bool) -> None:
        currentPoint = self.drivetrain.getLocation()
        if initial_call:
            self.startPoint = currentPoint
        if currentPoint.distance(self.startPoint) >= self.distanceInches:
            self.done()
        else:
            self.drivetrain.arcadeDrive(self.driveSpeed, 0.0)
```

To run it with button Y, add this to `teleopPeriodic()` in `robot.py`:

```
if self.gamepad.getYButtonPressed():
    self.driveActions.driveDistance(speed=0.9, inches=10)
```

This table shows some differences between the code above and the `Commands`
method to move the robot with a button press. 

| In Commands | Here in MagicBot |
|---|---|
| Schedule a command | `engage()` starts the state machine. Here `force=True` lets a fresh button press replace an unfinished action. |
| `initialize()` saves where the move started | `initial_call` is true on the first call to a state, so we save the robot’s position there. |
| `execute()` and `isFinished()` run while the command is active | The state checks the distance from the saved position and requests motion if there’s still work to do. |
| `end()` stops the robot | `done()` ends the action. As in Lesson 03, `will_reset_to(0.0)` clears the drivetrain request at the end of each loop. If no one asks for motion next time, it gets zero. |

Notice that we defined the function `driveDistance`, which we will
call, and also defined its state machine (decorated with `@state()`)
that would actually make the action happen. The `self.engage(<state-name>)` 
dictates which of the state machines to use, as there could be many
different ones defined in one file.

`getLocation()` gives the robot’s estimated `x` and `y` on the floor in
inches. The drivetrain uses the encoders and gyro to keep that estimate
up to date. This is called **odometry**. Just like the Commands version,
the state saves its starting point and checks the straight-line distance
from that point each time it runs.

Suppose you press Y at `(30, 0)` while the robot is facing forward along
the `x` axis. It should drive **another** 10 inches, to `(40, 0)`. If you
back up instead, `(20, 0)` is also 10 inches from the starting point.
The target distance is 10 in either case; the sign of `speed` tells the
robot which way to drive.

In `robot.py`, add an A-button branch after the Y-button branch to move the
robot 10 inches backwards. Call
`self.driveActions.driveDistance(speed=-0.7, inches=10)`. The minus sign
means reverse, and `0.7` means 70% motor effort. The distance stays positive.
       

### Who gets the steering wheel?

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

In the **Commands** version, `addRequirements(drivetrain)` let the
scheduler interrupt the default arcade-drive command while a move ran.
Here, `teleopPeriodic()` only sends stick requests if
`self.driveActions.is_executing` is false and it didn’t just start an
action. This is another reason why the type hint for `driveActions`
comes before `drivetrain` in `MyRobot`: that lets the action write its
request before the drivetrain uses it in `execute()`.

If a state has `must_finish=True`, a momentary button press can start a
move that takes many loops. That doesn’t make the action uninterruptible.
Try tapping D-pad up mid-move: the `.done()` that is written in many
of the button-press `if` statements cancels the action before resetting
the encoder and gyro readings it was using as a reference.

### Turn a corner instead of driving a leg

In `compononents/turn_actions.py`, `turn_corner()` does nearly the
same thing, except it saves the gyro reading and checks how far the
robot has turned since then. Try adding a left-bumper branch that
calls `rotateAngle(-45, 0.6, timeout=3.0)`. With this interface,
positive degrees ask for a right turn and negative degrees ask for a
left turn. The code converts the target from degrees to radians to
compare it with the RobotPy XRP gyro. The `z-heading` dashboard value
is still in degrees.

In the **Commands** version, `.withTimeout(5)` wrapped the turn command
so that they would timeout after 5 sec. Here, MagicBot has a special state
variable called `state_tm`, the seconds since that step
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
the number of repetitions changes. Each side is eight inches.

### Try the same route in autonomous

![RobotPy Simulator Window](auton.png)
In the **Commands** version, autonomous starts a command returned by
`getAutonomousCommand()`. Here, MagicBot looks in the `autonomous`
directory and lists out the possible choices in the 
RobotPy Simulator window.  To choose your autonomous mode, do the following:

* Set Robot State (yellow circle) to Disabled.
* In the top menu, you'll see Options like "Workspace," "View," etc. Open (1) NetworkTables -> (2) SmartDashboard -> (3) Autonomous Mode. This opens a separate chooser window.  **NOTE**: You are not clicking on the window "NetworkTables" that has options like "Persistent Values". It has to be the top menu. 
* In the new "Autonomus" window (4), select the option you want to try. 
4. In Robot State (yellow circle), click Autonomous to run the selected routine.

To switch routines, go back to Disabled, pick a different option, then click Autonomous again. MagicBot reads the selection when autonomous starts.

The chooser uses the `MODE_NAME` from `autonomous/square.py`.
Select **Half Square** in the starter (or **Full Square** in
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
(inches) and `z-heading` (degrees). From the starting pose, positive `x` is
forward and positive `y` is left. `getPose()` and `getLocation()` give you
the same inch coordinates in Python. If you pass a pose to `resetOdometry()`,
give it `x` and `y` in inches too. Does a four-sided route get closer to your
mark than you did with the joystick?

# Advanced material

If you look at the code `components/drive_actions.py` you'll see that
the state machines are ready made to be used as sequences, each preparing
to call the other one in case there are turns remaining. That took advanced
planning, and  also feels unecessarily complicated compared to just
chaining actions together in a `for` loop. There are a lot of things
that I like about MagicBot, and long-term users argue that the slight
clunkiness of making these chained command sequences means the authors
better own the entire sequence rather than potentially screwing up because
of one wrong function in the Commands sequence. My jury is still deciding. 
