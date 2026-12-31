# Lesson 03: The same robot with MagicBot

This folder is the **same robot as `Lesson02`**, rebuilt with
[MagicBot](https://robotpy.readthedocs.io/en/stable/magicbot/) instead of
WPILib's command-based framework (`commands2`).

## Running it

From `Lesson03/`, run:

```bash
python -m robotpy sim --xrp
```

If it burps, you might need dependencies, so run `python -m pip install -r requirements.txt`.

Let’s drive the same robot again, this time with MagicBot. In the GUI,
drag your gamepad down to `Joystick[0]`, then set **Robot State** to
**Teleoperated**. Drive it for a few seconds. It should feel
familiar. Now open `robot.py`: where did the `ArcadeDrive` command go?
Follow the joystick values from `teleopPeriodic()` to
`Drivetrain.execute()` and you’ll see who does that work now.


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

If you remember those three rules, you can read the whole folder.

### What is this “injection”?

Open `robot.py` and find `self.leftMotor` in `createObjects()`. Now open
`components/drivetrain.py` and find `leftMotor: xrp.XRPMotor`. Where did the
drivetrain’s motor come from? MagicBot saw the matching name and handed the
drivetrain the motor we already created. That’s what *injection* means here.

Here's another way to think about it. Inside `robot.py` we have:
```
    def createObjects(self) -> None: # the "-> None" is a type hint
       ...
       self.leftMotor = xrp.XRPMotor(0)
```
and then in `components/drivetrain.py` we have:
```
class Drivetrain:
    leftMotor: xrp.XRPMotor # this is a magicbot injection
```
Note that doing this means we can access `self.leftMotor` even though
we never explicitly defined it. I found that it helps me to think about
component injection as being identical to normal class initalization
but with the mandatory injection hint. 
```
class Drivetrain:
    def __init__(self, leftmotor: xrpMotor): # this is a mandatory type hint
        self.leftMotor = leftMotor
```

Do I need every type hint I see? No. MagicBot uses a class attribute
annotation like `leftMotor: xrp.XRPMotor` to find the motor this component
needs in `robot.py`. These are mandatory. But the actual type hints, like
`x: float, i: int` and `-> None` are not required; they are basically
helpful for you, the reader, so know what's going on. So, MagicBot can
run without the type hints, but not without the component injection. 


---

## 2. The file structure between `Commands2` and `MagicBot`

```
Lesson03/
├── robot.py                     # MyRobot(magicbot.MagicRobot)
├── components/
│   ├── drivetrain.py            # Drivetrain component
│   └── arm.py                   # Arm component
├── autonomous/
│   └── drive_forward.py         # DriveForward(AutonomousStateMachine)
```

Compare that to `Lesson02`:

```
Lesson02/
├── robot.py                     # MyRobot(commands2.TimedCommandRobot)
├── robotcontainer.py            # RobotContainer: wiring
├── subsystems/
│   ├── drivetrain.py            # Drivetrain(commands2.Subsystem)
│   └── arm.py                   # Arm(commands2.Subsystem)
└── commands/
    ├── arcadedrive.py           # ArcadeDrive(commands2.Command)
    └── movearm.py               # MoveArm(commands2.Command)
```

With MagicBot, the `commands/` folder is gone. `robotcontainer.py` is gone. The
`subsystems` became `components`. The `ArcadeDrive` command became a method
call in `robot.py`, and the `MoveArm` command became a method call
in `teleopPeriodic()`.

Hold on. "Method Call??" That's the formal term for a function that is
defined within a class.
```
class foo:
   def __init__(self, x=1):
      self.x=x
   def bar(self, y):
      print(self.x + y)
```
Here, `foo` is the class. `bar` is a method. if we later typed `p = foo(4)`
somewhere, that would be an instantiation of the class foo. And `p.bar(3)`
would be a method call of "bar". If you want even more vocab, "x" and "bar"
are both "attributes" of the class. `x` is often called a "data attribute", "field", or "instance variable", while `bar` is a "method." You can call a
method because it's a function. You can't call a variable. 

---

## 3. `robot.py`: hardware and the main loop

Here's a rundown and (another) explanation of what you always find
 in `robot.py`.
 
```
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

### What the two injections (type hints) do?

```
drivetrain: Drivetrain
arm: Arm
```

These lines are not comments and they are not decoration. MagicBot reads
them and says:

- "There should be a component called `self.drivetrain` whose class is
  `Drivetrain`."
- "Create it for me."
- "Look at its type hints and inject anything it asks for."

You never write `self.drivetrain = Drivetrain()`. MagicBot does it.

### What `createObjects()` does

It creates every motor, encoder, sensor, servo, and joystick **once**.
This is the only place where port numbers and device numbers appear.
That makes wiring changes easy to find.

**Important:** do not refer to your injected classes
(i.e. `self.drivetrain` or `self.arm`) inside `createObjects()`. They
have not been created yet. MagicBot creates on its own **after**
`createObjects()` returns.

### `teleopPeriodic()`

```
def teleopPeriodic(self) -> None:
    forward = -self.gamepad.getRawAxis(1)
    rotation = self.gamepad.getRawAxis(0)
    self.drivetrain.arcadeDrive(forward, rotation)
```

That is the whole driver-control code that was written in Lesson 1.
In this project, we will add a deadband and the arm button. Note that
this one function (method) replaces `commands/arcadedrive.py`, the
`MoveArm` command, and the button bindings in `RobotContainer`.

There is no command object, no scheduler, and no `addRequirements()`
because there is no competition for the drivetrain. Only `teleopPeriodic`
and the autonomous state machine ever call `arcadeDrive()`.

Hold on. "State Machine??" In physics, a "state" is a complete description of
something at one time, like its position and velocity. Here, we can
think of a "state" as being one "step" in a process. A "state machine"
is something that does a physical process, like driving with a joystick,
or moving in a box pattern with pauses, turns, and movements. The great
thing about a state machine is that while one of them is working, the
robot can do other things (they are "non-blocking loops"). 

---

## 4. Let's look at the `components/drivetrain.py` file in detail.

### Which hardware does the drivetrain need?

Here is the top of the class. Notice first of all this is just a vanilla
"class," not a child of anything like in the `Commands2` framework. Immediately below the class definition, we find the injection request.

```
class Drivetrain:
    leftMotor: xrp.XRPMotor
    rightMotor: xrp.XRPMotor
    leftEncoder: wpilib.Encoder
    rightEncoder: wpilib.Encoder
    gyro: xrp.XRPGyro
    # ...
```

MagicBot matches these **names and types** against the attributes
(things we defined) in `MyRobot`. If `robot.py` creates
`self.leftMotor` and the component asks for `leftMotor: xrp.XRPMotor`,
the component gets it. If the name is misspelled or the type does not
match, MagicBot stops at startup with a clear error. That is much
nicer than a `None` blowing up mid-match.

Remember, it's only in `robot.py`'s `createObjects()` where we create
the motors, encoders, and gyro that the drivetrain will ask for:

```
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

### component `setup()`

After the component class is defined (including injections), we need
a `setup()` function:

```
def setup(self) -> None:
    self.rightMotor.setInverted(True)
    self.leftEncoder.setDistancePerPulse(...)
    self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
    self.odometry = DifferentialDriveOdometry(...)
```

`setup()` runs **once**, after injection. Use it for configuration that
needs the injected hardware.

Note: If you are saying to yourself "Hey, in a normal python class, we
would have put all these `setup` definitions into the `__init__`,"
you're totally right.  But there is no `__init__()` function in
MagicBot component classes.

### `arcadeDrive()` stores a component request

```
def arcadeDrive(self, fwd: float, rot: float) -> None:
    self.forward = fwd
    self.rotation = rot
```

Notice that this method does **not** write to the motors. It only
"remembers" (or stores) what was requested in appropriate variables
. This is the MagicBot pattern:

**First you set all the needed values. `execute()` acts on them.**

Why split it up? The joystick or the autonomous routine asks for
motion first. Then `execute()` uses that request. That way it controls
the ordering and priority. In this particular project, we’ll apply the
deadband where we read the joystick so it doesn’t wipe out a small
speed requested by autonomous.

### `execute()` acts

```
def execute(self) -> None:
    self.drive.arcadeDrive(self.forward, -self.rotation, False)

    pose = self.odometry.update(...)
    SmartDashboard.putNumber("x", pose.x)
    # ...
```

In teleop, each component's `execute()` runs after `robot.py`'s
`teleopPeriodic()`. The starter code you are looking at uses the
stored request to drive the motors, then updates odometry. In the
project below, we’ll add the virtual bumper here, so it works for both
joystick driving and autonomous.

### What if nobody asks the robot to drive?

What do we do if there is no actual request being made at a given time? We
need to tell the component what values to use by default:

The `will_reset_to()` function is used during the class definition to
define default values. You'll see these lines in the definition of `Drivetrain` following all the injections:
```
forward = will_reset_to(0.0)
rotation = will_reset_to(0.0)
```

Internally, this is creating a `self.forward` and `self.rotation` for
the `Drivetrain` class, except we have wrapped these definitions in
`will_reset_to`, which is telling the component to save these in
special memory as the default values. When the `execute()` call is
made, you can think of `arcadeDrive()` as if it leaves a note for
`execute()` saying “Here’s how I want to drive during this 20-ms
periodic call."  After `execute()` uses it, MagicBot erases that note
and resets its variables back to the default values it saved. On the
next 20-ms periodic call, if nobody asks for another `execute` then
forward and rotation are both zero. If someone does as for an
`execute`, then the motion will continue.  As we'll see later with
autonomous, the calls ask to drive every loop, even though the speed
stays the same.

### What should the drivetrain do when we disable?

We have to explicitly tell is via:

```
def on_disable(self) -> None:
    self.drive.arcadeDrive(0, 0)
```

MagicBot doesn’t call `execute()` while the robot is disabled. Setting
`self.forward = 0.0` only changes the stored request. We want the drivetrain
to clear its motor output as soon as the robot is disabled, so
`on_disable()` sends zero directly.

---

## 5. `components/arm.py`: the smallest possible component

In Lesson 1, `arm.py` was really short, just enough to move the arm to
whatever angle was requested. We need the same here:

```
class Arm:
    armServo: xrp.XRPServo

    def setup(self) -> None:
        self.angle = 0.0 

    def setAngle(self, degrees: float) -> None:
        self.angle = degrees

    def execute(self) -> None:
        self.armServo.setAngle(self.angle)
```

The structure does just things:

1. It asks for one piece of hardware.
2. `setAngle()` only stores the request.
3. `execute()` writes it to the servo.

Hang on!!! There is no `angle=will_reset_to(0)` declaration in the
class definition, no `stop()` function, and no `on_disable()`
function. Why not?  In Lesson 1, we moved the arm to a particular position
and wanted it to stay there, even after disabling the robot. 

* If we defined a `will_reset_to` of zero, then the second you stop
asking the arm to do something, it will go to zero degrees. That wasn't 
what we wanted.
* Drive motors get requests to move and keep moving until someone tells them
to stop. A servo motor stops on its own once it reaches its requested position. So there is no need for a stop function.
* Once the arm is set, it stays there. So there is nothing special to do
when the robot is disabled. **If** you wanted the arm to go back to a special
position when the robot is disabled, then you would have needed that function. 

We've defined how the arm should move, but not yet defined what makes it
move. That's the user with a button press. That goes in `robot.py` in the 
`teleopPeriodic()` function, e.g.

```
if self.gamepad.getRawButton(1):      # "A" held
    self.arm.setAngle(90)
else:                                   # "A" released
    self.arm.setAngle(0)
```

---

## 6. `autonomous/drive_forward.py`: a state machine

In our first lessons, we used a commands-based sequence that looked like this:

```
forward.andThen(stop)
```

MagicBot uses a state machine, and for these, we need to use the special
child class:

```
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

That "@" is called a "decorator" in python. The "@" decorator is a
shortcut that wraps a function or class inside another function to
modify or extend its behavior at definition time. For MagicBot, the
"@" decorators you see above attach metadata (like duration, ordering,
and interruption rules) so MagicBot knows how to run, time, and
transition between them during its 50 Hz robot loop. Clearly there is a lot
to learn in autonomous coding for MagicBot.

Here's a brief rundown of what each item in this class does:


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

# Project: add deadband, the virtual bumper, and the arm

Now let’s add in the three things we built in Lesson 02. Where should each
one go? The deadband and the A button both start with the joystick, so put
them in `teleopPeriodic()`. The bumper needs to work even when autonomous is
driving, so put it in `Drivetrain.execute()`.

### Deadband

A deadband is a property of the **joystick**, not the drivetrain.
Autonomous commands may legitimately ask for small speeds, so the
deadband must not live in `Drivetrain.arcadeDrive()`.

Add `import wpimath` and `DEADBAND = 0.1` near the top of `robot.py`,
then change `teleopPeriodic()` to:

```
def teleopPeriodic(self) -> None:
    # Ignore joystick values near zero.
    forward = wpimath.applyDeadband(-self.gamepad.getRawAxis(1), DEADBAND)
    rotation = wpimath.applyDeadband(self.gamepad.getRawAxis(0), DEADBAND)

    self.drivetrain.arcadeDrive(forward, rotation)
```

### Virtual bumper: `components/drivetrain.py`, in `execute()`

If the sensor sees something closer than 0.15 m, the drivetrain should
ignore a request to move forward. Put that check in `Drivetrain.execute()`
so the same rule applies in teleop and autonomous:

```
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

```
commands/movearm.py          # MoveArm(commands2.Command)
robotcontainer.py            # JoystickButton(..., 1).onTrue(...).onFalse(...)
```

In MagicBot, the arm component already exposes `setAngle()`. Add this to
`teleopPeriodic()`, after the call to `arcadeDrive()`:

```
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

```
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

```
MagicRobot loop
  ├── DriveForward state machine
  │     └── drivetrain.arcadeDrive(0.5, 0.0)   # store request
  ├── Drivetrain.execute()                     # bumper + drive motors
  ├── Arm.execute()
  └── will_reset_to                            # forward = 0, rotation = 0
```

### Entering disabled mode

```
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

```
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

```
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

