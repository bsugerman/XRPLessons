# Everything can't be in robot.py.

You'll notice in Lessons 1 and 2 that everything was put into the
`robot.py` file. That's fine for one joystick and two motors, but it
becomes unmaintainable once you add a second mechanism, autonomous
routines, and multiple drivers. A command-based structure gives each
piece of hardware and each behavior a clear home, and lets WPILib
coordinate them for you. There is another structure called magicbot,
which we'll get to later. (If you want to compare now, the same robot
written with MagicBot is in `Lesson04/`.)

---

# Why WPILib uses the command-based structure

## 1. The problem with "everything in `robot.py`"

In `Lesson01`/`Lesson02`, `MyRobot.robotPeriodic()` does all of this
every 20 ms:

```
fwd_speed = wpimath.applyDeadband(-self.joystick.getRawAxis(1), DEADBAND)
turn_speed = wpimath.applyDeadband(self.joystick.getRawAxis(0), DEADBAND)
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
mode. `robotPeriodic()` turns into hundreds of lines of "if this
button, then that motor." It becomes hard to read, hard to test, and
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
probides robot classes that call this for you. In Lesson 4, we'll be
using the `TimedCommandRobot` class in `robot.py` for `MyRobot()`.

`TimedCommandRobot.robotPeriodic()` clso calls
`CommandScheduler.getInstance().run()` for you.

- It calls `execute()` on running commands.
- It calls `periodic()` on subsystems.
- It handles button bindings and interruptions.

For this, we have to introduce a new class, called `RobotContainer`.
We could put this in `robot.py` but for readability, let's put it in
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

That is how the autonomous routine in `Lesson03` is built: a sequence of small, reusable commands.

### Automatic periodic calls

`Drivetrain.periodic()` runs because the scheduler calls it. You don't
have to remember `self.drivetrain.periodic()` in `robotPeriodic()`.

### Separation of concerns

Hardware lives in subsystems. Behavior lives in commands. Wiring lives
in `RobotContainer`. Each file stays small and readable.

---

## 4. Concrete mapping from Lesson02 # Lesson04

| Lesson02 | Lesson03 / `Lesson_subsystems` |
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

That is why `Lesson04` uses `RobotContainer`, `TimedCommandRobot`,
subsystems, and commands: it is the structure WPILib is designed
around, and it is what real FRC teams use to keep complex robots
understandable.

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
calls that are in the commands version in this Lesson 3 directory.

* `robot.py`
  * class `MyRobot(wpilib.TimedCommandRobot)`
    * 
    * 
    * ...
* `robotcontainer.py`
 * class RobotContainer`: central wiring for subsystems, controls, and autonomous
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

In Lesson 01, we added deadband and stopping if the sensor is 0.15-m from an obstacle. Put those into this `commands` version of the robot control system. My version is in the `answers/` directory. 

# Up Next:

The next lesson shows how to use a completely different architecture called `magicbot`. After Lesson 04, you will see that many of the lessons have a "C" or "M" after them, which means they are written for the `commands` or `magicbot` methods, respectively. 

## A few notes

- `TimedCommandRobot` runs the command scheduler automatically in `robotPeriodic()`, so `Drivetrain.periodic()` is called by the scheduler.
- Lesson01’s joystick driving logic moved from `robot.py:robotPeriodic()` to `commands/arcadedrive.py:execute()` as the drivetrain’s default command.
