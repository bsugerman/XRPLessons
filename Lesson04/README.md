# Lesson 3, again: the same robot with MagicBot

This folder is the **same robot as `Lesson03`**, rebuilt with
[MagicBot](https://robotpy.readthedocs.io/en/stable/magicbot/) instead of
WPILib's command-based framework (`commands2`).

The goal is not "one framework is better." The goal is to see that both
frameworks answer the same question:

> Where does each piece of code belong?

They just draw the boundaries differently.

| | Command-based (`Lesson03`) | MagicBot (`Lesson04`) |
|---|---|---|
| Hardware owner | `Subsystem` | component (plain class) |
| One behavior | `Command` | method on a component |
| "Always running" behavior | default command | `execute()` + `will_reset_to` |
| Sequence of steps | `Command` group / `SequentialCommandGroup` | `StateMachine` |
| Wiring | `RobotContainer` | `createObjects()` + type hints |
| Loop driver | `CommandScheduler` | `MagicRobot` |

---

## 1. The big idea

MagicBot has three rules:

1. **All hardware is created in one place:** `MyRobot.createObjects()`.
2. **Components are plain Python classes.** They do not create motors.
   They declare what they need with type hints, and MagicBot hands it
   to them. This is called **dependency injection**.
3. **Every component has an `execute()` method.** MagicBot calls it once
   per control loop. That is where the component does its work.

If you remember those three rules, you can read the whole folder.


What is this "injection"?  It means giving access to components
(motors, sensors, etc) without having to manually define/pass them
with a class `__init__`. Yeah, what? Here is the drivetrain from this lesson, written both ways.


| CommandsV2 | MagicBot |
| :--- | :--- |
| <pre lang="python"><code>import commands2<br>import wpilib<br>import xrp<br>from wpilib.drive import DifferentialDrive<br><br><br>class Drivetrain(commands2.Subsystem):<br>    def __init__(self) -> None:<br>        super().__init__()<br>        self.leftMotor = xrp.XRPMotor(0)<br>        self.rightMotor = xrp.XRPMotor(1)<br>        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)<br>        # ... encoders, gyro, odometry ...<br><br>    def arcadeDrive(self, fwd: float, rot: float) -> None:<br>        self.drive.arcadeDrive(fwd, -rot, False)<br><br><br>class ArcadeDrive(commands2.Command):<br>    def __init__(self, drive, forward, rotation) -> None:<br>        super().__init__()<br>        self.drive = drive<br>        self.forward = forward<br>        self.rotation = rotation<br>        self.addRequirements(self.drive)<br><br>    def execute(self) -> None:<br>        self.drive.arcadeDrive(self.forward(), self.rotation())<br><br><br>class RobotContainer:<br>    def __init__(self) -> None:<br>        self.drivetrain = Drivetrain()<br>        self.joystick = wpilib.Joystick(0)<br>        self.drivetrain.setDefaultCommand(<br>            ArcadeDrive(<br>                self.drivetrain,<br>                lambda: -self.joystick.getRawAxis(1),<br>                lambda: self.joystick.getRawAxis(0),<br>            )<br>        )</code></pre> | <pre lang="python"><code>import magicbot<br>import wpilib<br>import xrp<br>from magicbot import will_reset_to<br>from wpilib.drive import DifferentialDrive<br><br><br>class Drivetrain:<br>    leftMotor: xrp.XRPMotor<br>    rightMotor: xrp.XRPMotor<br>    # ... encoder, gyro, sensor type hints ...<br><br>    forward = will_reset_to(0.0)<br>    rotation = will_reset_to(0.0)<br><br>    def setup(self) -> None:<br>        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)<br>        # ... encoders, gyro, odometry ...<br><br>    def arcadeDrive(self, fwd: float, rot: float) -> None:<br>        self.forward = fwd<br>        self.rotation = rot<br><br>    def execute(self) -> None:<br>        self.drive.arcadeDrive(self.forward, -self.rotation, False)<br><br><br>class MyRobot(magicbot.MagicRobot):<br>    drivetrain: Drivetrain<br><br>    def createObjects(self) -> None:<br>        self.leftMotor = xrp.XRPMotor(0)<br>        self.rightMotor = xrp.XRPMotor(1)<br>        self.joystick = wpilib.Joystick(0)<br><br>    def teleopPeriodic(self) -> None:<br>        self.drivetrain.arcadeDrive(<br>            -self.joystick.getRawAxis(1),<br>            self.joystick.getRawAxis(0),<br>        )</code></pre> |

Deadband, encoder setup, odometry, and the virtual bumper are left out
of this snippet so the framework difference is easier to see. They are
the same in both versions.

---

## 2. The files

```text
Lesson04/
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

Compare that to `Lesson03`:

```text
Lesson03/
├── robot.py                     # MyRobot(commands2.TimedCommandRobot)
├── robotcontainer.py            # RobotContainer: wiring
├── subsystems/
│   ├── drivetrain.py            # Drivetrain(commands2.Subsystem)
│   └── arm.py                   # Arm(commands2.Subsystem)
└── commands/
    └── arcadedrive.py           # ArcadeDrive(commands2.Command)
```

The `commands/` folder is gone. `robotcontainer.py` is gone. The
subsystems became components. The `ArcadeDrive` command became a method
call in `robot.py`.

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
        self.joystick = wpilib.Joystick(0)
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
    forward = -self.joystick.getRawAxis(1)
    rotation = self.joystick.getRawAxis(0)
    self.drivetrain.arcadeDrive(forward, rotation)
```

That is the whole driver-control story. It replaces
`commands/arcadedrive.py` and the default-command binding in
`RobotContainer`.

There is no command object, no scheduler, and no `addRequirements()`
because there is no competition for the drivetrain. Only `teleopPeriodic`
and the autonomous state machine ever call `arcadeDrive()`.

---

## 4. `components/drivetrain.py`: injection and `execute()`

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
    self.forward = wpimath.applyDeadband(fwd, DEADBAND)
    self.rotation = wpimath.applyDeadband(rot, DEADBAND)
```

Notice that this method does **not** write to the motors. It only
remembers what was requested. This is the MagicBot pattern:

> Control methods set values. `execute()` acts on them.

Why? Because it guarantees that all decisions for one control loop are
made before any motor is written. It also makes `will_reset_to` work.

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
  │     └── drivetrain.arcadeDrive(fwd, rot)   # store request
  ├── Drivetrain.execute()                     # read request, drive motors
  ├── Arm.execute()                            # write servo angle
  └── will_reset_to                             # forward = 0, rotation = 0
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

| `Lesson03` (command-based) | `Lesson04` |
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

## 11. Exercises

1. **Add an arm button.** In `teleopPeriodic()`, if
   `self.joystick.getRawButton(1)` is pressed, call
   `self.arm.setAngle(90)`. Otherwise call `self.arm.setAngle(0)`.
   Notice that you did not need a command class.

2. **Add a second autonomous mode.** Create
   `autonomous/turn_right.py` with a class that has a different
   `MODE_NAME`. It will appear in the dashboard chooser automatically.

3. **Make the virtual bumper smarter.** Replace the `MIN_DIST` stop with
   the PID version from `Lesson04`. The only code that changes is
   `Drivetrain.execute()`.

4. **Break injection on purpose.** Rename `self.leftMotor` to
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

---

## 13. The one-sentence summary

> Command-based asks *"which command owns the drivetrain right now?"*
> MagicBot asks *"what did the components request this loop?"*

Both keep hardware code out of `robot.py`. MagicBot does it with
injection and `execute()`; command-based does it with subsystems, commands,
and a scheduler.
