# Lesson 02: Everything can't be in robot.py.

You'll notice in Lesson 1 that everything was put into the `robot.py`
file. That's fine for one joystick, two motors, and a few commands,
but it becomes unmaintainable once you add multiple mechanisms,
autonomous routines, and multiple drivers. A **command-based
structure** gives each piece of hardware and each behavior a clear
home, and lets WPILib coordinate them for you. There is another
structure called magicbot, which we'll get to later. (If you want to
compare now, the same robot written with MagicBot is in `Lesson03/`.)

Note that moving forward, any lesson that ends in "C" will use the
`Commands` framework presented here.

---

# Why WPILib uses the command-based structure

## 1. The problem with "everything in `robot.py`"

In `Lesson01`, `MyRobot.robotPeriodic()` does all of this
every 20 ms:

```
fwd_speed = wpimath.applyDeadband(-self.controller.getRawAxis(1), 0.1)
turn_speed = wpimath.applyDeadband(self.controller.getRawAxis(0), 0.1)
if self.drivetrain.getDistanceToObstacle() < MIN_DIST and fwd_speed > 0:
    fwd_speed = 0.
self.drivetrain.arcadeDrive(fwd_speed, turn_speed)
self.drivetrain.periodic()
```

That works, but notice what's mixed together:

- reading the controller,
- filtering the input,
- safety logic (obstacle avoidance),
- driving the motors,
- updating odometry.

Now imagine adding an arm, an elevator, an intake, and an autonomous
mode.  It becomes hard to read, hard to test, and
easy to break: two pieces of code can fight over the same motor.

---

## 2. The command-based idea

WPILib splits the robot into three roles:

### Subsystems own hardware

A subsystem owns a group of related hardware and exposes safe operations.

- Example: `Drivetrain` owns the motors, encoders, gyro, and odometry.
- It provides `arcadeDrive(fwd, rot)` and `stop()`.

> Rule of thumb: only a subsystem talks directly to its motors and sensors.

### Commands describe one action over time

A command is a small, reusable behavior.

- Examples: `DriveDistance`, `RotateAngle`, `ArcadeDrive`.
- A command has `initialize()`, `execute()`, `end()`, and `isFinished()`.
- It declares which subsystem(s) it needs.

### The scheduler decides what runs

Instead of coding `robotPeriodic()` manually in `robot.py`, WPILib
provides robot classes that call this for you. In this lesson, we'll be
using the `TimedCommandRobot` class in `robot.py` for `MyRobot()`.

`TimedCommandRobot.robotPeriodic()` also calls
`CommandScheduler.getInstance().run()` for you.

- It calls `execute()` on running commands.
- It calls `periodic()` on subsystems.
- It handles button bindings and interruptions.

For this, we have to introduce a new class, called `RobotContainer`.
We could put everything in `robot.py` but for readability, let's put it in
its own `robotcontainer.py` file. `RobotContainer()` is the wiring
diagram: it creates subsystems, binds buttons to commands, and chooses
the autonomous command.

---

## 3. What the scheduler buys you

This is the part that is hard to appreciate until you've felt the pain
without it.

### Automatic conflict resolution

If two commands require the same subsystem, the scheduler will not run
them at the same time. The newer command interrupts the older one.

No more "two pieces of code both writing to the drivetrain."

### Default commands

The drivetrain can have a default `ArcadeDrive` command. It:

- runs during teleop
- automatically stops when a button-triggered command (like `DriveDistance`)
takes over
- automatically resumes when that command ends

You don't write any "is the button held?" bookkeeping.

### Composability

Commands snap together:

```
forward8inches.andThen(right90degrees).andThen(forward8inches)
```

That is how the autonomous routine in `Lesson04C` is built: a sequence
of small, reusable commands.

### Automatic periodic calls

`Drivetrain.periodic()` runs because the scheduler calls it. You don't
have to remember `self.drivetrain.periodic()` in `robotPeriodic()`.

### Separation of concerns

Hardware lives in subsystems. Behavior lives in commands. Wiring lives
in `RobotContainer`. Each file stays small and readable.

---

## 4. Concrete mapping from Lesson01 

| Lesson01 | Lesson02 (you are here)  |
|---|---|
| `MyRobot.robotPeriodic()` reads joystick and drives | `ArcadeDrive.execute()` as the drivetrain's default command |
| `drivetrain.arcadeDrive(...)` called every loop | `ArcadeDrive.execute()` calls it |
| `drivetrain.periodic()` called manually | Called automatically by `CommandScheduler` |
| All setup in `robotInit()` | `RobotContainer.__init__()` creates subsystems and bindings |
| No reusable actions | `DriveDistance`, `RotateAngle`, `GoToPoint`, etc. |

---

## 5. When is the simple `TimedRobot` fine?

It is fine for a first lesson or a tiny robot: one joystick, one
drivetrain, no autonomous.

The moment you want reusable actions, autonomous sequences, or more
than one mechanism, the command-based structure pays for itself.

---

## 6. A good way to phrase it for new coders

> `TimedRobot` asks *"what should happen this loop?"*  
> Command-based asks *"what action should the robot be doing right now?"*  
> The scheduler turns the second question into the first, so you don't have to.

That is why `Lesson04C` and beyond uses `RobotContainer`,
`TimedCommandRobot`, subsystems, and commands: it is the structure
WPILib is designed around, and it is what real FRC teams use to keep
complex robots understandable.

---

# Lesson 1 written as commands.

This "lesson" is just to read and compare the structure of Lesson 1 to
what is in this directory. Here is an architecture of what was in Lesson 1:

* `robot.py`
  * class `MyRobot(wpilib.TimedRobot)`
    * `robotInit()`:  creates joystick, drivetrain.Drivetrain(), arm.Arm()
    * `robotPeriodic()`: reads joystick, applies deadband, obstacle-avoidance check, drivetrain.arcadeDrive(), drivetrain.periodic()
    * `teleopInit(), teleopPeriodic()`: not used
    * `autonomousInit(), autonomousPeriodic()`: not used
* `drivetrain.py`
  * class `Drivetrain(commands2.Subsystem)`
    * ` __init__()`: sets up `XRPMotor`,`Encoder`,`XRPGyro`,`DifferentialDrive`, etc.
    * `periodic()`: updates odometry, publishes to `SmartDashboard`
    * `arcadeDrive(fwd,rot)`: drives robot
    * Encoders, odometry, sensors
* `arm.py`
  * `__init__()`: creates `xrp.XRPServo`
  * `setAngle()`: moves servo

Now fill in the architecture below with the files, classes, and function
calls that are in the commands version in this Lesson 02 directory.

* `robot.py`
  * class `MyRobot(wpilib.TimedCommandRobot)`
    * 
    * 
    * ...
* `robotcontainer.py`
 * `class RobotContainer`: central wiring for subsystems, controls, and autonomous
   * `__init__()`: 
   * 
   * 
   * ...
* `subsystems/arm.py`
  * class ...
    * 
    * ...
* `subsystems/drivetrain.py`
  * class ...
    * 
    * 
    * ...
* `commands/...`
  * class ...
    * 
    * 
    * ...

# Project: 

In Lesson 01, we added deadband, stopping if the sensor is 0.15-m from
an obstacle, and moving the arm. Put those into this `commands`
version of the robot control system. My version is in the `answers/`
directory.

Remember, the organizational structure is:
* `subsystems/` files only know the hardware, so in there we create the functions to control hardware. These also hold the rules that must be followed no matter who calls the function. 
* `commands/` files only know how to create behaviors, so we define what hardware will do for a single use case. 
* `robotcontainer.py` holds the `RobotContainer()` class, which is the wiring, i.e. "button X makes this happen..."

## Deadband and distance sensor

Both of these touch the drivetrain, but they belong in different layers. 
The **subsystem** is
`subsystems/drivetrain.py`, and the **command** to actually make the
drivebase do things is `commands/arcadedrive.py`.

The deadband has to be applied to forward and rotation values
when they are being sent to control the drive, so these go in the **commands** file. We need to edit `commands/arcadedrive.py` so the `execute` function reads:
```
    def execute(self) -> None:
        fwd = wpimath.applyDeadband(self.forward(), DEADBAND)
        rot = wpimath.applyDeadband(self.rotation(), DEADBAND)
        self.drive.arcadeDrive(fwd, rot)
```
Note that we are using `wpimath` so be sure to import it at the top of that
file.

The rule "never hit an object within 0.15 meters" applies to every use
and user of the drive system, including autonomous. So that goes into
the **subsystem** file. We need to change the forward speed before
passing it to the drive, so add that logic to the `arcadeDrive`
function in `subsystems/drivetrain.py`:

```
def arcadeDrive(self, fwd: float, rot: float) -> None:
    # Safety invariant: no caller may drive forward into an obstacle.
    if self.getDistanceToObstacle() < 0.15 and fwd > 0:
        fwd = 0.0

    self.drive.arcadeDrive(fwd, -rot, False)
```

## Move the arm

We have a subsystem for the arm already made for us, in `subsystems/arm.py`
which has the functions needed to define the arm subsystem and has the
only control call we will need: `setAngle`. What we don't have is a command
to actually move the arm. Commands have a minimum structure that includes

* `initialize()`: when the command starts, this is what your robot must do.
* `execute()`: what should the robot do while the command is in progress?
* `end()`: what should the robot do when the command is finished?
* `isFinished()`: when do you consider the command to be finished?

For moving the arm, the servo simply moves it in one action, so there is no
need for an `execute()` or `end()` function. The minimum `MoveArm` command
will look like this:
```
import commands2

from subsystems.arm import Arm


class MoveArm(commands2.Command):
    def __init__(self, arm: Arm, angle: float) -> None:
        super().__init__()
        self.arm = arm
        self.angle = angle
        self.addRequirements(arm)

    def initialize(self) -> None:
        self.arm.setAngle(self.angle)

    def isFinished(self) -> bool:
        return True
```
You need to put that code into a new file `commands/movearm.py`.

Now we need the wiring, which is in `robotcontainer.py` to tell a
button press what to actually do.

In the import statements, we need to add
```
from commands2.button import JoystickButton
from commands.movearm import MoveArm
```
and then to "bind buttons to actions," inside the `configureButtonBindings()` function, add
```
arm_button = JoystickButton(self.controller, 1)   # button 1 = "A"
arm_button.onTrue(MoveArm(self.arm, 90))        # pressed  -> up
arm_button.onFalse(MoveArm(self.arm, 0))        # released -> down
```

Note: In Lesson 04C, you will see a different way to move the arm. 

# Up Next:

The next lesson shows how to use a completely different framework
called `magicbot`. After that, you will see that many of the
lessons have a "C" or "M" after them, which means they are written for
the `commands` or `magicbot` methods, respectively.

## A few notes

- `TimedCommandRobot` runs the command scheduler automatically in `robotPeriodic()`, so `Drivetrain.periodic()` is called by the scheduler.
- Lesson01’s joystick driving logic moved from `robot.py:robotPeriodic()` to `commands/arcadedrive.py:execute()` as the drivetrain’s default command.

# Advanced Material:

## Naming convensions

You'll typically see in these codes that I've tried to use the normal
Python naming conventions (PEP 8). I'm not a computer scientist nor
was I ever trained in this, so I'm doing my best and will often violate
the "internal helpers" rule below, because it feels a little foreign:

| What you're naming | Convention | Examples |
|---|---|---|
| Files and modules | Lowercase, with underscores where they improve readability | `drive_distance.py`, `tail_wag.py` |
| Classes | `PascalCase`: capitalize the first letter of each word | `DriveDistance`, `RobotContainer` |
| Your own functions, methods, and variables | `snake_case`: lowercase words separated by underscores | `three_wags()`, `set_angle()`, `target_distance_m` |
| Constants | `UPPER_SNAKE_CASE` | `MAX_SPEED_MPS`, `WAG_CENTER_DEGREES` |
| Internal helpers | Start the name with an underscore | `_limit_forward_speed()` |
| WPILib methods you call or override | Keep WPILib's exact spelling | `robotInit()`, `isFinished()`, `addRequirements()` |

## Type Hinting

In these codes I have tried very hard to give a type hint to everything in
class and function defitions. But, python does not require any of these, and
honestly I think they can become very cumbersome when you have to go
into someone else's library and figure out the correct primitive, or when
you are allowing one variable to be many different kinds of input type.

## Math functions and `_clip`

In Lesson04, you'll find the custom function `def _clip(x, minimum, maximum)`
and if you're familiar with numpy, you'll ask yourself "why aren't you
using `np.clip`"??? Similarly, in this lessons's `drivetrain.py` you find
`math.pi` and `math.nan`. Why not use numpy?? Honestly, it's only because
I wanted to keep the number of required python libraries to a minimum at
these early stages. You are more than free to install numpy in your
python distribution and use it instead. If you are using pycharm, then
you should add that to the requirements files in the appropriate
directories. 
