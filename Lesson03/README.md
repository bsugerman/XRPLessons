# Lesson 03: The same robot with MagicBot

This folder is the **same robot as `Lesson02`**, rebuilt with
[MagicBot](https://robotpy.readthedocs.io/en/stable/magicbot/) instead of
WPILib's command-based framework (`commands2`).

## Running it

From `Lesson03/`, run:

```bash
python -m robotpy sim --xrp
```

Let’s drive the same robot again, this time with MagicBot. Drive it for a few
seconds. It should feel familiar. Now open `robot.py`: where did the
`ArcadeDrive` command go? Follow the joystick values from `teleopPeriodic()`
to `Drivetrain.execute()` and you’ll see who does that work now.

If you still need the dependencies, run `python -m pip install -r requirements.txt`.
MagicBot comes from `robotpy-wpilib-utilities`. To run without the simulator
window, add `--nogui` to the run command.

The robot drives the same way, but the code is organized differently:

| | Command-based (`Lesson02`) | MagicBot (you are here) |
|---|---|---|
| Hardware owner | `Subsystem` | component (plain class) |
| One behavior | `Command` | method on a component |
| "Always running" behavior | default command | `execute()` + `will_reset_to` |
| Sequence of steps | `Command` group / `SequentialCommandGroup` | `StateMachine` |
| "Wiring" | `RobotContainer` | `createObjects()` + type hints |
| Loop driver | `CommandScheduler` | `MagicRobot` |

"Wiring" is shorthand here -- what connects buttons to behavior (and not
physical wires on the robot).

We'll look at more differences between the two frameworks in the 2nd
half of Lesson06.

---

## 1. The big idea

Here’s how we’ll organize this robot with MagicBot:

1. **All hardware is created in one place:** `MyRobot.createObjects()`.
2. **Components are plain Python classes.** They get their motors from `MyRobot`.
   They declare what they need with type hints, and MagicBot hands it
   to them. This is called **dependency injection**.
3. **Our components do their work in `execute()`.** MagicBot calls it once
   per enabled control loop.

Do I need every type hint I see? No. MagicBot uses a class attribute
annotation like `leftMotor: xrp.XRPMotor` to find the motor this component
needs. A method’s `-> None` just tells the reader that it doesn’t return a
value. Python can run the method without it.

If you remember those three rules, you can read the whole folder.

### What is this “injection”?

Open `robot.py` and find `self.leftMotor` in `createObjects()`. Now open
`components/drivetrain.py` and find `leftMotor: xrp.XRPMotor`. Where did the
drivetrain’s motor come from? MagicBot saw the matching name and handed the
drivetrain the motor we already created. That’s what *injection* means here.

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
        self.gamepad = wpilib.Joystick(0)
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
    forward = -self.gamepad.getRawAxis(1)
    rotation = self.gamepad.getRawAxis(0)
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

### Which hardware does the drivetrain need?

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

In `robot.py`, `createObjects()` creates the motors, encoders, and gyro that
the drivetrain asks for:

```python
class MyRobot(magicbot.MagicRobot):
    ...
    def createObjects(self) -> None:
        ...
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
        ...
```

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
    self.drive.arcadeDrive(self.forward, -self.rotation, False)

    pose = self.odometry.update(...)
    SmartDashboard.putNumber("x", pose.x)
    # ...
```

In teleop, `execute()` runs after `teleopPeriodic()`. The starter uses the
stored request to drive the motors, then updates odometry. In the project
below, we’ll add the virtual bumper here so it works for both joystick
driving and autonomous.

### What if nobody asks the robot to drive?

```python
forward = will_reset_to(0.0)
rotation = will_reset_to(0.0)
```

`arcadeDrive()` leaves a note for `execute()`: “Here’s how I want to drive this
time through the loop.” After `execute()` uses it, MagicBot erases the note.
If nobody writes a new one on the next loop, forward and rotation are both
zero. That’s why the autonomous state asks to drive every loop, even though
the speed stays the same.

### What should the drivetrain do when we disable?

```python
def on_disable(self) -> None:
    self.drive.arcadeDrive(0, 0)
```

MagicBot doesn’t call `execute()` while the robot is disabled. Setting
`self.forward = 0.0` only changes the stored request. We want the drivetrain
to clear its motor output as soon as the robot is disabled, so
`on_disable()` sends zero directly.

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

A drive request lasts one loop; the arm remembers its last position target.
Both components follow the same pattern: **request, then execute.**
The arm component doesn’t decide *when* to move. In the project, you’ll
make that decision in `teleopPeriodic()` in `robot.py`:

```python
if self.gamepad.getRawButton(1):      # "A" held
    self.arm.setAngle(90)
else:                                   # "A" released
    self.arm.setAngle(0)
```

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

The order is the same idea as in teleop: MagicBot runs the state machine
first, then `Drivetrain.execute()`. The drivetrain uses the request from
that same loop.

---

## 7. Project: add deadband, the virtual bumper, and the arm

Now let’s add back the three things we built in Lesson 02. Where should each
one go? The deadband and the A button both start with the joystick, so put
them in `teleopPeriodic()`. The bumper needs to work even when autonomous is
driving, so put it in `Drivetrain.execute()`.

### Deadband: `robot.py`, in `teleopPeriodic()`

A deadband is a property of the **joystick**, not the drivetrain.
Autonomous commands may legitimately ask for small speeds, so the
deadband must not live in `Drivetrain.arcadeDrive()`.

Add `import wpimath` and `DEADBAND = 0.1` near the top of `robot.py`,
then change `teleopPeriodic()` to:

```python
def teleopPeriodic(self) -> None:
    # Ignore joystick values near zero.
    forward = wpimath.applyDeadband(-self.gamepad.getRawAxis(1), DEADBAND)
    rotation = wpimath.applyDeadband(self.gamepad.getRawAxis(0), DEADBAND)

    self.drivetrain.arcadeDrive(forward, rotation)
```

### Virtual bumper: `components/drivetrain.py`, in `execute()`

If the sensor sees something closer than 0.15 m, the drivetrain should
ignore a request to move forward. Put the check in `Drivetrain.execute()`
so the same rule applies in teleop and autonomous:

```python
def execute(self) -> None:
    fwd = self.forward

    # Block forward motion when the obstacle is too close.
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

In MagicBot, the arm component already exposes `setAngle()`. Add this to
`teleopPeriodic()`, after the call to `arcadeDrive()`:

```python
if self.gamepad.getRawButton(1):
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

## 8. Common mistakes

| Mistake | What happens | Fix |
|---|---|---|
| Creating motors in a component's `__init__` | injection has nothing to give; hardware is duplicated | create hardware in `createObjects()` |
| Using a component in `createObjects()` | `AttributeError` | use it in `teleopPeriodic()` or `setup()` |
| Forgetting `execute()` | MagicBot refuses to start | add `execute()` |
| Writing motors in `arcadeDrive()` instead of `execute()` | `will_reset_to` becomes pointless; ordering gets confusing | store in the control method, act in `execute()` |
| Only clearing the drive request in `on_disable()` | `execute()` won’t run to apply that request | send zero directly in `on_disable()` |
| Calling `self.drivetrain.arcadeDrive()` once in a state and expecting it to persist | request is reset at the end of the loop | call it every loop from the state function |
| Applying the deadband in `Drivetrain.arcadeDrive()` | autonomous commands get their small speeds zeroed | apply it in `teleopPeriodic()`, where the joystick is read |
| Putting the virtual bumper in `teleopPeriodic()` | autonomous commands bypass the safety rule | put it in `Drivetrain.execute()` |

---

## 9. The one-sentence summary

> Command-based asks *"which command owns the drivetrain right now?"*
> MagicBot asks *"what did the components request this loop?"*

Both keep motor control separate from joystick input. MagicBot does it
with components and `execute()`; Commands2 does it with subsystems,
commands, and a scheduler.

# Advanced Material

## Why doesn’t `Arm` have the same methods as `Drivetrain`?

What would happen if we put `will_reset_to(0.0)` on the arm’s angle? If we
asked the arm to move up once, its target would reset to zero at the end of
the loop. On the next enabled loop, it would be sent back down. In this
lesson, the A button sends a new target when you let go. That’s a choice
we made in `teleopPeriodic()`, not something the arm does automatically.

`Drivetrain.stop()` puts zero in the two drive requests for `execute()` to
use. `Drivetrain.on_disable()` sends zero directly because `execute()` won’t
run while disabled. The arm has no `on_disable()` here, so it remembers its
target and uses it again when `execute()` runs. Another mechanism, like an
elevator, might need to clear an old target when the robot is disabled.

## Hooks

Who calls `on_disable()`? MagicBot does, as the robot enters disabled mode,
if the component defines it. That’s what we mean by a *hook*: a method the
framework calls for you at a specific moment. You choose when to call
`stop()` yourself.

## The control loop, step by step

Here’s the order after you’ve finished the project.

### Teleop

```text
MagicRobot loop
  ├── teleopPeriodic()
  │     ├── apply deadband to joystick axes
  │     ├── drivetrain.arcadeDrive(fwd, rot)   # store request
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
  ├── Drivetrain.execute()                     # bumper + drive motors
  ├── Arm.execute()
  └── will_reset_to                            # forward = 0, rotation = 0
```

### Entering disabled mode

```text
MagicRobot
  └── Drivetrain.on_disable()                   # write 0 to motors directly
```

## Lifecycle reference

| Method | When it runs | Use it for |
|---|---|---|
| `createObjects()` | once, at startup | creating motors, sensors, joystick |
| `setup()` | once, after injection | configuring injected hardware |
| `teleopPeriodic()` | every teleop loop | reading the gamepad |
| `execute()` | every enabled loop | driving motors, updating odometry |
| `on_enable()` | when an enabled mode starts | resetting state |
| `on_disable()` | when the robot enters disabled mode | stopping motors directly |
| `@timed_state` / `@state` methods | while their state is active | running an autonomous step |

## The drivetrain, side by side

Here’s the basic joystick drive written both ways. The hardware setup and
the project features are shortened or left out so you can focus on how the
joystick request reaches the motors.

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
        self.gamepad = wpilib.Joystick(0)
        drive = ArcadeDrive(
            self.drivetrain,
            lambda: -self.gamepad.getRawAxis(1),
            lambda: self.gamepad.getRawAxis(0),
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
        self.gamepad = wpilib.Joystick(0)

    def teleopPeriodic(self) -> None:
        self.drivetrain.arcadeDrive(
            -self.gamepad.getRawAxis(1),
            self.gamepad.getRawAxis(0),
        )
```

</td>
</tr>
</table>

## Side-by-side translation

| `Lesson02` (command-based) | `Lesson03` (MagicBot) |
|---|---|
| `MyRobot(commands2.TimedCommandRobot)` | `MyRobot(magicbot.MagicRobot)` |
| `RobotContainer.__init__()` creates subsystems | `createObjects()` creates hardware; MagicBot creates components from class annotations |
| `Drivetrain(commands2.Subsystem)` | `Drivetrain` (plain class) |
| `Drivetrain.periodic()` | `Drivetrain.execute()` |
| `Drivetrain.arcadeDrive()` writes motors immediately | `arcadeDrive()` stores; `execute()` writes |
| `ArcadeDrive(commands2.Command)` as the default drive command | `teleopPeriodic()` requests motion; `will_reset_to(0.0)` clears it at the end of the loop |
| `addRequirements(drivetrain)` | no equivalent needed here |
| `CommandScheduler` runs commands | `MagicRobot` calls `execute()` on components |
| `SequentialCommandGroup` | `StateMachine` |
| `commands2.Command` `isFinished()` | `self.done()` |
| Deadband in `ArcadeDrive.execute()` | Deadband in `teleopPeriodic()` |
| Virtual bumper in `Drivetrain.arcadeDrive()` | Virtual bumper in `Drivetrain.execute()` |
| `MoveArm` command + `JoystickButton` binding | `self.arm.setAngle()` in `teleopPeriodic()` |

