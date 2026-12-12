# Lesson 03: The same robot with MagicBot

This folder is the **same robot as `Lesson02`**, rebuilt with
[MagicBot](https://robotpy.readthedocs.io/en/stable/magicbot/) instead of
WPILib's command-based framework (`commands2`).

The goal is not "one framework is better." The goal is to see that both
frameworks answer the same question:

> Where does each piece of code belong?

They just draw the boundaries differently.

| | Command-based (`Lesson02`) | MagicBot (you are here) |
|---|---|---|
| Hardware owner | `Subsystem` | component (plain class) |
| One behavior | `Command` | method on a component |
| "Always running" behavior | default command | `execute()` + `will_reset_to` |
| Sequence of steps | `Command` group / `SequentialCommandGroup` | `StateMachine` |
| Wiring | `RobotContainer` | `createObjects()` + type hints |
| Loop driver | `CommandScheduler` | `MagicRobot` |

We'll look at more differences in the 2nd half of Lesson06.

---

## 1. The big idea

MagicBot has three rules:

1. **All hardware is created in one place:** `MyRobot.createObjects()`.
2. **Components are plain Python classes.** They do not create motors.
   They declare what they need with type hints, and MagicBot hands it
   to them. This is called **dependency injection**.
3. **Every component has an `execute()` method.** MagicBot calls it once
   per control loop. That is where the component does its work.

**Note:** the "type hints" in #2 above are also called "class
attribute annotations" or "dependency injections." They are mandatory,
and also totally different from the optional type hinting that you can
skip when you write class and function definitions (more formally
called "method paremeters" and "return values."

If you remember those three rules, you can read the whole folder.

## What is this "injection"?

It means giving access to components (motors, sensors, etc) without
having to manually define/pass them with a class `__init__`. Yeah,
what? Here is the drivetrain from this lesson, written both ways.

<table>
<tr>
<th>CommandsV2</th>
<th>MagicBot</th>
</tr>
<tr>
<td valign="top">

```python
import commands2
import wpilib
import xrp
from wpilib.drive import DifferentialDrive


class Drivetrain(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)
        self.drive = DifferentialDrive(
            self.leftMotor,
            self.rightMotor,
        )

    def arcadeDrive(
        self, fwd: float, rot: float
    ) -> None:
        self.drive.arcadeDrive(fwd, -rot, False)


class ArcadeDrive(commands2.Command):
    def __init__(
        self, drive, forward, rotation
    ) -> None:
        super().__init__()
        self.drive = drive
        self.forward = forward
        self.rotation = rotation
        self.addRequirements(self.drive)

    def execute(self) -> None:
        self.drive.arcadeDrive(
            self.forward(),
            self.rotation(),
        )


class RobotContainer:
    def __init__(self) -> None:
        self.drivetrain = Drivetrain()
        self.controller = wpilib.Joystick(0)
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.controller.getRawAxis(1),
            lambda: self.controller.getRawAxis(0),
        )
        self.drivetrain.setDefaultCommand(drive)
```

</td>
<td valign="top">

```python
import magicbot
import wpilib
import xrp
from wpilib.drive import DifferentialDrive


class Drivetrain:
    leftMotor: xrp.XRPMotor
    rightMotor: xrp.XRPMotor

    forward = magicbot.will_reset_to(0.0)
    rotation = magicbot.will_reset_to(0.0)

    def setup(self) -> None:
        self.drive = DifferentialDrive(
            self.leftMotor,
            self.rightMotor,
        )

    def arcadeDrive(
        self, fwd: float, rot: float
    ) -> None:
        self.forward = fwd
        self.rotation = rot

    def execute(self) -> None:
        self.drive.arcadeDrive(
            self.forward,
            -self.rotation,
            False,
        )


class MyRobot(magicbot.MagicRobot):
    drivetrain: Drivetrain

    def createObjects(self) -> None:
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)
        self.controller = wpilib.Joystick(0)

    def teleopPeriodic(self) -> None:
        self.drivetrain.arcadeDrive(
            -self.controller.getRawAxis(1),
            self.controller.getRawAxis(0),
        )
```

</td>
</tr>
</table>



Deadband, encoder setup, odometry, and the virtual bumper are left out
of this snippet so the framework difference is easier to see. They are
the same in both versions.

---

## 2. The files

```text
Lesson03/
├── robot.py                     # MyRobot(magicbot.MagicRobot)
├── components/
│   ├── __init__.py
│   ├── drivetrain.py            # Drivetrain component
│   └── arm.py                   # Arm component
├── autonomous/
│   ├── __init__.py
│   └── drive_forward.py         # DriveForward(AutonomousStateMachine)
├── requirements.txt
└── pyproject.toml
```

Compare that to `Lesson02`:

```text
Lesson02/
├── robot.py                     # MyRobot(commands2.TimedCommandRobot)
├── robotcontainer.py            # RobotContainer: wiring
├── subsystems/
│   ├── drivetrain.py            # Drivetrain(commands2.Subsystem)
│   └── arm.py                   # Arm(commands2.Subsystem)
└── commands/
    └── arcadedrive.py           # ArcadeDrive(commands2.Command)
    └── movearm.py               # MoveArm(commands2.Command)
```

The `commands/` folder is gone. `robotcontainer.py` is gone. The
subsystems became components. The `ArcadeDrive` command became a method
call in `robot.py`, and the `MoveArm` command became a method call
in `teleopPeriodic()`.

---

## 3. `robot.py`: hardware and the main loop

```python
class MyRobot(magicbot.MagicRobot):
    drivetrain: Drivetrain
    arm: Arm

    def createObjects(self) -> None:
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)
        self.leftEncoder = wpilib.Encoder(4, 5)
        self.rightEncoder = wpilib.Encoder(6, 7)
        self.gyro = xrp.XRPGyro()
        # ...
        self.controller = wpilib.Joystick(0)
```

### What the two type hints do

```python
drivetrain: Drivetrain
arm: Arm
```

These lines are not comments and they are not decoration. MagicBot reads
them and says:

- "There should be a component called `drivetrain` whose class is
  `Drivetrain`."
- "Create it for me."
- "Look at its type hints and inject anything it asks for."

You never write `self.drivetrain = Drivetrain()`. MagicBot does it.

### What `createObjects()` does

It creates every motor, encoder, sensor, servo, and joystick **once**.
This is the only place where port numbers and device numbers appear.
That makes wiring changes easy to find.

> **Important:** do not touch `self.drivetrain` or `self.arm` inside
> `createObjects()`. They have not been created yet. MagicBot creates
> them after `createObjects()` returns.

### `teleopPeriodic()`

```python
def teleopPeriodic(self) -> None:
    forward = -self.controller.getRawAxis(1)
    rotation = self.controller.getRawAxis(0)
    self.drivetrain.arcadeDrive(forward, rotation)
```

That is the whole driver-control story **before the project**. In the
project below you will add a deadband and the arm button right here.
This replaces `commands/arcadedrive.py`, the `MoveArm` command, and the
button bindings in `RobotContainer`.

There is no command object, no scheduler, and no `addRequirements()`
because there is no competition for the drivetrain. Only `teleopPeriodic`
and the autonomous state machine ever call `arcadeDrive()`.

---

## 4. Let's look at the `components/drivetrain.py` file in detail.

### injection

The top of the class is the injection request:

```python
class Drivetrain:
    leftMotor: xrp.XRPMotor
    rightMotor: xrp.XRPMotor
    leftEncoder: wpilib.Encoder
    rightEncoder: wpilib.Encoder
    gyro: xrp.XRPGyro
    # ...
```

MagicBot matches these **names and types** against the attributes on
`MyRobot`. If `robot.py` creates `self.leftMotor` and the component asks
for `leftMotor: xrp.XRPMotor`, the component gets it. If the name is
misspelled or the type does not match, MagicBot stops at startup with a
clear error. That is much nicer than a `None` blowing up mid-match.

If you open up `robot.py`, you'll see that it *does* define all of these
type hints in `drivetrain.py` file in the `createObjects` function of
`robot.py`.

```
class MyRobot(magicbot.MagicRobot):
    ...
    def createdObjects(self) -> None:
        ....
        # The XRP has the left and right motors set to
        # PWM channels 0 and 1 respectively.
        self.leftMotor = xrp.XRPMotor(0)
        self.rightMotor = xrp.XRPMotor(1)

        # The XRP has onboard encoders that are hardcoded
        # to use DIO pins 4/5 and 6/7 for the left and right.
        self.leftEncoder = wpilib.Encoder(4, 5)
        self.rightEncoder = wpilib.Encoder(6, 7)

        # Onboard sensors.
        self.gyro = xrp.XRPGyro()
        ....
````

### `setup()`

```python
def setup(self) -> None:
    self.rightMotor.setInverted(True)
    self.leftEncoder.setDistancePerPulse(...)
    self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
    self.odometry = DifferentialDriveOdometry(...)
```

`setup()` runs **once**, after injection. Use it for configuration that
needs the injected hardware. Do not put this in `__init__`: at
`__init__` time the injected variables do not exist yet.

### `arcadeDrive()` stores a request

```python
def arcadeDrive(self, fwd: float, rot: float) -> None:
    self.forward = fwd
    self.rotation = rot
```

Notice that this method does **not** write to the motors. It only
remembers what was requested. This is the MagicBot pattern:

> Control methods set values. `execute()` acts on them.

Why? Because it guarantees that all decisions for one control loop are
made before any motor is written. It also makes `will_reset_to` work. It
also does **not** apply the deadband. A deadband is a property of
the joystick, so it belongs in `teleopPeriodic()`. Autonomous commands
may legitimately ask for small speeds and should not be zeroed. 

### `execute()` acts

```python
def execute(self) -> None:
    fwd = self.forward

    if self.getDistanceToObstacle() < MIN_DIST and fwd > 0:
        fwd = 0.0

    self.drive.arcadeDrive(fwd, -self.rotation, False)

    pose = self.odometry.update(...)
    SmartDashboard.putNumber("x", pose.x)
    # ...
```

This runs once per enabled loop, right after `teleopPeriodic()`. It
contains exactly the code that used to live in
`Drivetrain.periodic()` plus the drive call.
`MIN_DIST` is defined near the top of this file. This is the same
safety invariant as Lesson02: it applies to every caller, including
the autonomous state machine.

### `will_reset_to` is a default command

```python
forward = will_reset_to(0.0)
rotation = will_reset_to(0.0)
```

At the **end** of every loop, MagicBot sets these back to `0.0`.

So if `teleopPeriodic()` calls `arcadeDrive()`, the values are used and
then cleared. If nothing calls `arcadeDrive()` this loop, the values are
already `0.0`, and the robot stops.

That is the MagicBot equivalent of a default command:

| Command-based | MagicBot |
|---|---|
| `drivetrain.setDefaultCommand(ArcadeDrive(...))` | `forward = will_reset_to(0.0)` |
| Default command stops when another command takes over | Values reset every loop, so nobody has to "take over" |
| Scheduler decides who runs | Last caller in the loop wins; next loop starts clean |

### `on_disable()` is not optional

```python
def on_disable(self) -> None:
    self.drive.arcadeDrive(0, 0)
```

`execute()` is **not called while the robot is disabled**. If you only
set `self.forward = 0.0`, the motors would keep their last PWM value. So
`on_disable()` writes zero to the motors directly.

This is a common MagicBot mistake. Remember:

- `execute()` = enabled loops only.
- `on_disable()` = your one chance to make hardware safe when disabled.

---

## 5. `components/arm.py`: the smallest possible component

```python
class Arm:
    armServo: xrp.XRPServo

    def setup(self) -> None:
        self.angle = 0.0

    def setAngle(self, degrees: float) -> None:
        self.angle = degrees

    def execute(self) -> None:
        self.armServo.setAngle(self.angle)
```

Three things to notice:

1. It asks for one piece of hardware.
2. `setAngle()` only stores the request.
3. `execute()` writes it to the servo.

A servo holds its position, so writing the same angle every loop is
harmless. The important part is the shape: **request, then execute.**
The component does not decide *when* to move. That is the job of
`teleopPeriodic()` in `robot.py`:

```python
if self.controller.getRawButton(1):      # "A" held
    self.arm.setAngle(90)
else:                                   # "A" released
    self.arm.setAngle(0)
    
---

## 6. `autonomous/drive_forward.py`: a state machine

Command-based sequences look like this:

```python
forward.andThen(stop)
```

MagicBot uses a state machine:

```python
class DriveForward(magicbot.AutonomousStateMachine):
    MODE_NAME = "Drive Forward"
    DEFAULT = True

    drivetrain: Drivetrain

    @magicbot.timed_state(duration=2.0, first=True, next_state="stop")
    def drive(self) -> None:
        self.drivetrain.arcadeDrive(0.5, 0.0)

    @magicbot.state
    def stop(self) -> None:
        self.drivetrain.stop()
        self.done()
```

- `MODE_NAME` is the name shown in the dashboard chooser.
- `DEFAULT = True` makes it the default selection.
- `@timed_state(duration=2.0, ...)` runs `drive()` for two seconds.
- `next_state="stop"` names the next step.
- `@state` runs until it calls `next_state()` or `done()`.
- `self.done()` ends the autonomous routine.

Every state function runs once per autonomous loop. That is why `drive()`
calls `arcadeDrive()` every loop: the request is cleared by
`will_reset_to`, so it has to be renewed.

> **Ordering matters in teleop, but not here.** In autonomous, MagicBot
> runs the state machine first, then `Drivetrain.execute()`. So the
> request is fresh when the drivetrain uses it.

---

## 7. The control loop, step by step

### Teleop

```text
MagicRobot loop
  ├── teleopPeriodic()
  │     └── apply deadband to joystick axes
  │     └── drivetrain.arcadeDrive(fwd, rot)   # store request
  │     └── arm.setAngle()                     # store request
  ├── Drivetrain.execute()                     # bumper + drive motors
  ├── Arm.execute()                            # write servo angle
  └── will_reset_to                            # forward = 0, rotation = 0
```

### Autonomous

```text
MagicRobot loop
  ├── DriveForward state machine
  │     └── drivetrain.arcadeDrive(0.5, 0.0)   # store request
  ├── Drivetrain.execute()                     # read request, drive motors
  ├── Arm.execute()
  └── will_reset_to                             # forward = 0, rotation = 0
```

### Disabled

```text
MagicRobot loop
  └── Drivetrain.on_disable()                   # write 0 to motors directly
```

---

## 8. Lifecycle reference

| Method | When it runs | Use it for |
|---|---|---|
| `createObjects()` | once, at startup | creating motors, sensors, joystick |
| `setup()` | once, after injection | configuring injected hardware |
| `teleopPeriodic()` | every teleop loop | reading the controller |
| `execute()` | every enabled loop | driving motors, updating odometry |
| `on_enable()` | when a mode starts | resetting state |
| `on_disable()` | when the robot is disabled | stopping motors directly |
| `@timed_state` / `@state` | every autonomous loop | autonomous steps |

---

## 9. Side-by-side translation

| `Lesson02` (command-based) | `Lesson03` (MagicBot) |
|---|---|
| `MyRobot(commands2.TimedCommandRobot)` | `MyRobot(magicbot.MagicRobot)` |
| `RobotContainer.__init__()` creates subsystems | `createObjects()` creates hardware; type hints create components |
| `Drivetrain(commands2.Subsystem)` | `Drivetrain` (plain class) |
| `Drivetrain.periodic()` | `Drivetrain.execute()` |
| `Drivetrain.arcadeDrive()` writes motors immediately | `arcadeDrive()` stores; `execute()` writes |
| `ArcadeDrive(commands2.Command)` | `teleopPeriodic()` calls `drivetrain.arcadeDrive()` |
| `drivetrain.setDefaultCommand(drive)` | `forward = will_reset_to(0.0)` |
| `addRequirements(drivetrain)` | no equivalent needed |
| `CommandScheduler.getInstance().run()` | `MagicRobot` calls `execute()` for you |
| `SequentialCommandGroup` | `StateMachine` |
| `commands2.Command` `isFinished()` | `self.done()` |
| Deadband in `ArcadeDrive.execute()` | Deadband in `teleopPeriodic()` |
| Virtual bumper in `Drivetrain.arcadeDrive()` | Virtual bumper in `Drivetrain.execute()` |
| `MoveArm` command + `JoystickButton` binding | `self.arm.setAngle()` in `teleopPeriodic()` |
---

## 10. Running it

From this folder:

```bash
python -m robotpy sim --xrp
```

Headless:

```bash
python -m robotpy sim --xrp --nogui
```

The first run may need the dependencies:

```bash
python -m pip install -r requirements.txt
```

MagicBot comes from `robotpy-wpilib-utilities`, not from `commands2`.
That is why `robotpy-commands-v2` is **not** in `requirements.txt` for
this folder.

---

## 11. Project: add deadband, the virtual bumper, and the arm

In `Lesson02` you added three things to the command-based robot:

1. a joystick deadband,
2. a virtual bumper at 0.15 m,
3. an arm button.

This is the same robot. The features are the same, but the places they
live move because MagicBot has no command objects.

The organizational rule is the same as Lesson02:

* `components/` files own hardware **and the rules that must hold no
  matter who calls them**. The virtual bumper goes here.
* `teleopPeriodic()` in `robot.py` is the input/wiring layer. It is the
  MagicBot equivalent of `commands/arcadedrive.py` plus the button
  bindings, so the deadband and the arm button go here.
* There is no `commands/` folder, so the arm does not need a `MoveArm`
  class. A plain method call is enough.

### Deadband: `robot.py`, in `teleopPeriodic()`

A deadband is a property of the **joystick**, not the drivetrain.
Autonomous commands may legitimately ask for small speeds, so the
deadband must not live in `Drivetrain.arcadeDrive()`.

Add `import wpimath` and `DEADBAND = 0.1` near the top of `robot.py`,
then change `teleopPeriodic()` to:

```python
def teleopPeriodic(self) -> None:
    # 1. Input shaping: ignore joystick values near zero.
    forward = wpimath.applyDeadband(-self.controller.getRawAxis(1), DEADBAND)
    rotation = wpimath.applyDeadband(self.controller.getRawAxis(0), DEADBAND)

    # 2. Request a drive speed. Drivetrain.execute() applies the bumper.
    self.drivetrain.arcadeDrive(forward, rotation)

    # 3. Arm behavior. No command class is needed in MagicBot.
    if self.controller.getRawButton(1):      # "A" held
        self.arm.setAngle(90)
    else:                                   # "A" released
        self.arm.setAngle(0)
```

### Virtual bumper: `components/drivetrain.py`, in `execute()`

"Never drive forward into an obstacle" is a safety rule that should
hold for every caller, including the autonomous state machine. Add it
to `Drivetrain.execute()`:

```python
def execute(self) -> None:
    fwd = self.forward

    # Safety invariant: no caller may drive forward into an obstacle.
    if self.getDistanceToObstacle() < MIN_DIST and fwd > 0:
        fwd = 0.0

    self.drive.arcadeDrive(fwd, -self.rotation, False)
    ...
```

Define `MIN_DIST = 0.15` near the top of `components/drivetrain.py`.

Do **not** put the deadband in `Drivetrain.arcadeDrive()`. It is input
policy, not a drivetrain invariant. The finished `answers/` folder
keeps `arcadeDrive()` as a pure "store the request" method.

### Arm: `robot.py`, in `teleopPeriodic()`

The arm is the clearest place to see the framework difference. In
Lesson02 you needed:

```text
commands/movearm.py          # MoveArm(commands2.Command)
robotcontainer.py            # JoystickButton(..., 1).onTrue(...).onFalse(...)
```

In MagicBot, the arm component already exposes `setAngle()`. Just call
it when you read the button:

```python
if self.controller.getRawButton(1):
    self.arm.setAngle(90)
else:
    self.arm.setAngle(0)
```

`Arm.setAngle()` stores the angle, and `Arm.execute()` writes it to the
servo later in the same loop. No command object, no
`addRequirements()`, no button binding.

### Where each feature goes

| Feature | Lesson02 (commands2) | Lesson03 (MagicBot) | Why |
|---|---|---|---|
| Deadband | `commands/arcadedrive.py:execute()` | `robot.py:teleopPeriodic()` | It is input policy, so it belongs with the teleop input. |
| Virtual bumper | `subsystems/drivetrain.py:arcadeDrive()` | `components/drivetrain.py:execute()` | It is a safety invariant, so every caller gets it. |
| Arm | `MoveArm` command + `JoystickButton` | `self.arm.setAngle()` in `teleopPeriodic()` | MagicBot behaviors are method calls, not command objects. |

The finished version is in the `answers/` directory.

### Further exercises

1. **Add a second autonomous mode.** Create
   `autonomous/turn_right.py` with a class that has a different
   `MODE_NAME`. It will appear in the dashboard chooser automatically.

2. **Make the virtual bumper smarter.** Replace the `MIN_DIST` stop with
   the PID version from `Lesson05C`. The only code that changes is
   `Drivetrain.execute()`.

3. **Break injection on purpose.** Rename `self.leftMotor` to
   `self.left_motor` in `createObjects()`. Read the error MagicBot gives
   you at startup. Then fix it.
   
---

## 12. Common mistakes

| Mistake | What happens | Fix |
|---|---|---|
| Creating motors in a component's `__init__` | injection has nothing to give; hardware is duplicated | create hardware in `createObjects()` |
| Using a component in `createObjects()` | `AttributeError` | use it in `teleopPeriodic()` or `setup()` |
| Forgetting `execute()` | MagicBot refuses to start | add `execute()` |
| Writing motors in `arcadeDrive()` instead of `execute()` | `will_reset_to` becomes pointless; ordering gets confusing | store in the control method, act in `execute()` |
| Not stopping in `on_disable()` | motors keep running when disabled | write zero directly in `on_disable()` |
| Calling `self.drivetrain.arcadeDrive()` once in a state and expecting it to persist | request is reset at the end of the loop | call it every loop from the state function |
| Applying the deadband in `Drivetrain.arcadeDrive()` | autonomous commands get their small speeds zeroed | apply it in `teleopPeriodic()`, where the joystick is read |
| Putting the virtual bumper in `teleopPeriodic()` | autonomous commands bypass the safety rule | put it in `Drivetrain.execute()` |

---

## 13. The one-sentence summary

> Command-based asks *"which command owns the drivetrain right now?"*
> MagicBot asks *"what did the components request this loop?"*

Both keep hardware code out of `robot.py`. MagicBot does it with
injection and `execute()`; command-based does it with subsystems, commands,
and a scheduler.

# Advanced Material

## The `Arm` class does not have everything the `Drivtrain` does.

Look closely at the `Arm` class and you may notice that it does not
contain the `will_reset_to()` function that is definined in preamble to the
`Drivetrain` class. There are no `stop()` or 'on_disable()`
functions. Yet above, I told you that the `on_disable` and
`will_reset_to` are required.

`Drivetrain` has `forward` and `rotation` values that are one-loop requests.
Remember that MagicBot does one single loop of the class at at every periodic
call. For driving, if someone doesn't ask to be driving anymore, then they
need these two values to reset to 0. to mean "time to stop driving now." That is
why the `will_reset_to(0.)` is needed. But for the `Arm` class, `angle` is
a lasting target. If you press a button once to raise the arm, you ususally
want it to stay up after you let the button go. Resetting the angle to 0
at the end of each loop would send the arm back to 0-degrees on the next
loop unless you kept pushing the button.

`Drivetrain` has the `stop()` function because in driving, you might
need to stop the robot right away, without waiting for the entire execution
loop to finish. The serveo in `Arm` is given a position, not a speed, so
there is no need for a `stop()` function.

The `Arm` doesn't need to define a special arm treatment for when the
robot is disabled, because the servo only moves when it is called. However
`Drivetrain` needs to be sure to set velocities to zero, since a disabled
robot could have a joystick being pushed while being disabled. On the
other hand, suppose we started to move an elevator and disabled in the
middle of its path. We would want an `Elevator.on_disable()` function
so that the elevator didn't resume that old request to raise itself when
it is re-enabled.

## Hooks

The term "hook" is a method you can write that a frame calls for you at a
specific moment. `on_disable()` is a MagicBot hook. When the robot enters
disabled mode, MagicBot looks for `on_disable()` in each defined component.
If the component defines it, MagicBot calls it. Note that `stop()` is not
a hook, because you choose when to call it. So some people would describe
the elevator example above as "the `on_disable` hook stores a known stow target.



