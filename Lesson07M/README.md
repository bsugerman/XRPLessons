# Lesson 07M: Feedforward

Push the joystick a tiny bit. Hear that high-pitched whine? Now push a little
more. Still nothing. A little more and there it goes! You asked for a tiny
turn and the robot tried to leave the room. Can we make that first bit of
joystick travel actually do something?

This is the MagicBot twin of [Lesson 07C](../Lesson07C/). We’re back to the
simple [Lesson 03](../Lesson03/) setup: drive with the stick and hold **A**
to raise the arm. Here the only thing we’re trying to change is how the wheels
respond to the stick.

### A quick word about the XRP

The XRP is our practice robot. Its tiny motors, gears, weight, and four-AA
battery pack are different from what you’ll find on a full-size FRC robot.
The numbers you measure on this robot won’t go straight into the big robot’s
code. The idea will: figure out what it takes to move something, then use
that knowledge the next time you ask it to move.

## Why does it whine?

The motor controller switches the power on and off very quickly. Leave it on
for more of each cycle and the motor gets a bigger push. That’s called
**pulse-width modulation**, or PWM, and those pulses can make the motor and
its housing vibrate. At low effort you can hear the motor trying, even though
it hasn’t managed to turn.

Think of pushing a shopping cart that’s been sitting still. That first shove
has to get the wheels moving. Once they’re rolling, you can ease off and
keep walking. The XRP motor has its own tiny version of that first shove:
it has to get past **static friction**, the resistance that keeps the gears
and wheels sitting still.

Here’s the idea behind **feedforward**: give the motor the push we expect it
to need as soon as we ask it to move. We don’t have to wait for a sensor to
tell us, “Hey, the wheel still isn’t turning.” For our first guess, we’ll
find the smallest push that gets the XRP rolling and build that into the
joystick controls.

## Stage 1: Give it a little oomph

From `Lesson07M/`, install the packages if you haven’t already and run the
starter with an XRP connected:

```bash
python -m pip install -r requirements.txt
python -m robotpy sim --xrp
```

If MagicBot prints “no autonomous modes were loaded,” that’s expected.
This lesson is just for driving with the joystick.

Look at the values reported in the simulation for the controller as you push it:

![Controller axis values in the simulation window](images/joystick.png)

Try a slow turn. How far do you have to move the stick before the robot
starts to turn? Compare that with pushing straight ahead. If you’re working
without a robot, run `python -m robotpy sim` and set **analog input 2** to
`0.50 V`. That gives the simulated rangefinder a distance of `0.40 m`, so
the simple bumper lets you drive forward. You can check the numbers
there, but you’ll need the XRP to hear the whine and feel the change.

### Where does the joystick number go?

**In the Commands version**, the default `ArcadeDrive` command read and
filtered the stick in its `execute()` method. **Here**, open
[`robot.py`](robot.py): `teleopPeriodic()` reads the stick every loop, then
asks `self.drivetrain.arcadeDrive()` to remember the forward and turn numbers.
The drivetrain component’s `execute()` uses them a moment later to write
to the motors. Think “hand in the request, then let the component do the
work.”

Look for the two `applyDeadband()` calls in `teleopPeriodic()`. They ignore
tiny movements near the center of the stick so the robot doesn’t drift when
you let go. This is a property of the **joystick**, so this is where we’ll try
our first fix. The arm is simpler: **in Commands** a button binding started
`MoveArm`; **here** `teleopPeriodic()` asks the arm component for `90°` while
A is held and `0°` otherwise.

Add `import math` at the top of `robot.py` and put `kS = 0.5` next to
`DEADBAND`. Put the helper below before the `MyRobot` class. Here
`0.5` means **half the available motor effort**, not `0.5` volts. It’s a
starting guess; you can change it after trying your robot.

```python
def apply_ks(speed: float, ks: float = kS) -> float:
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)
```

Read it from the top: if the request is zero, leave it alone. Otherwise,
start the output at `kS` and use the rest of the range to respond to the
stick. At full stick you still get full effort. `math.copysign()` puts the
original plus or minus sign back so reverse stays reverse.

First, try leaving the two deadband calls in `teleopPeriodic()` and changing
just the drive request:

```python
self.drivetrain.arcadeDrive(apply_ks(forward), apply_ks(rotation))
```

Now push almost straight ahead. With `kS = 0.5`, a little turn request of
`0.10` *after deadband* becomes `0.55`. That’s a lot of turning for a thumb
that’s barely off-center.

### Keep the stick pointing the same way

Imagine an arrow from the center of the stick to where your thumb is holding
it. We want to make the arrow **longer** without swiveling it. The two axis
values are the arrow’s forward and sideways parts. `math.hypot()` gives us
its length. Apply the deadband and the boost to that length, then multiply
both parts by the same number.

```python
def feedforward(
    fwd: float, turn: float, ks: float = kS, deadband: float = DEADBAND
) -> tuple[float, float]:
    magnitude = math.hypot(fwd, turn)
    if magnitude <= deadband:
        return 0.0, 0.0

    # Rescale the usable part of the stick travel to run from 0 to 1.
    norm_mag = min((magnitude - deadband) / (1.0 - deadband), 1.0)
    scale_factor = apply_ks(norm_mag, ks) / magnitude
    return fwd * scale_factor, turn * scale_factor
```

In `teleopPeriodic()`, replace both deadband calls and the drive request
with these lines. Leave the arm call underneath them. Pass in the raw axes
this time: the helper already handles the deadband.

```python
forward, rotation = feedforward(
    -self.gamepad.getRawAxis(1), self.gamepad.getRawAxis(0)
)
self.drivetrain.arcadeDrive(forward, rotation)
```

Try that almost-straight turn again. Does the robot still try to make a
U-turn? To compare with the finished [Stage 1 project](stage1/), go into
`stage1/` and run `python -m robotpy sim --xrp` again.

## Stage 2: How much voltage will the wheel need?

Getting the wheels moving is one thing. What if you want them to roll at a
particular speed? Back to the shopping cart:

| When you’re pushing the cart… | What the motor model calls it |
|---|---|
| Give it a little shove to get it moving. | `kS`: voltage to get past static friction. |
| Keep pushing to cruise. A faster cruise takes more push. | `kV`: extra voltage for each meter per second of wheel speed. |
| Push harder for a moment to speed up. | `kA`: extra voltage for a requested acceleration, or change in speed. |

A **model** here is our best guess about how the motor will behave. We’ll
work on starting and cruising. Leave `kA` at `0.0` through Lessons 6–8;
it’ll make more sense later when we plan how quickly the robot should speed
up and slow down.

### 1. Ask WPILib for a voltage

WPILib already has a tool that does the motor-model math:
`SimpleMotorFeedforwardMeters`. The `Meters` part tells you to give it a
wheel speed in meters per second. What comes back is **volts**.

Try this in Python before connecting it to a motor. Start with `kS = 1.0`
volt so the numbers are easy to predict.

```python
from wpimath.controller import SimpleMotorFeedforwardMeters

kS = 1.0
kV = 0.0
kA = 0.0
feedforward = SimpleMotorFeedforwardMeters(kS, kV, kA)

for target_velocity in [-0.20, -0.10, 0.0, 0.10, 0.20]:
    print(target_velocity, feedforward.calculate(target_velocity))
```

Before you run it: does `0.20 m/s` get more voltage than `0.10 m/s`? Both get
`+1 V`. Reverse gives `−1 V`, and zero gives `0 V`. With `kV` off, the model
only knows about that first shove. Stage 1 also increased effort as you moved
the stick farther; we’ll get that kind of change back when we add `kV`.

### 2. WPILib says “3 volts.” What do we type?

The XRP’s `motor.set()` takes a **fraction** of the available effort:
`1.0` is full forward, `-1.0` is full reverse, and `0.0` is off. If our pack
is about `6 V`, then asking for `3 V` means sending `3 / 6 = 0.5`.

| If the model asks for… | Send this effort to the XRP |
|---|---:|
| +6 V | +1.0 |
| +3 V | +0.5 |
| +1 V | +0.167 |
| 0 V | 0 |
| −1 V | −0.167 |
| −3 V | −0.5 |
| −6 V | −1.0 |

What if the model asks for `8 V`? The battery doesn’t grow two more volts
just because we asked nicely. **Clamp** the effort: keep it between `-1.0`
and `+1.0` even when the math asks for more.

```python
MAX_VOLTAGE = 6.0
voltage = feedforward.calculate(target_velocity)
effort = voltage / MAX_VOLTAGE
effort = max(-1.0, min(1.0, effort))
# For straight driving, give both wheels the same request.
left_motor.set(effort)
right_motor.set(effort)
```

**So why does WPILib say the battery is 12 V?** The XRP’s hardware software
layer (the HAL) can’t read the actual pack voltage. When we ask
`RobotController.getBatteryVoltage()`, we get a default of **12 V**, even
though the pack is **nominally 6 V**. In versions that expose the generic
`setVoltage()` method on the XRP, it would divide a `6 V` request by `12`,
sending `0.5` effort. On our pack that’s roughly `3 V`. That’s why we divide
by `6` ourselves and call `set(effort)`. It’s an estimate; as the batteries
run down, half effort may give you less than `3 V`.

On the full-size robot, a compatible motor controller can take
`motor.setVoltage(voltage)` in place of `motor.set(effort)`. The model still
answers the same question: **How many volts do we think it’ll take?**

### 3. Try it on the robot, then give `kV` a turn

**In the Commands version**, the drivetrain used the model and wrote
to the motors inside `arcadeDrive()`. **Here**, `arcadeDrive()` still only
stores the request. Put the model in `setup()` and use it in `execute()`
in [the Stage 2 drivetrain](stage2/components/drivetrain.py). `setup()`
runs once after MagicBot has handed the component its hardware.

The encoder distance getters, such as `getAverageDistanceInch()`, still
return inches. The starter and Stage 1 also show dashboard `x` and `y`
in inches. In Stage 2, the dashboard shows `x` and `y` in meters and wheel
speeds in meters per second, matching the Commands version. To match the
Stage 2 reference, publish `pose.x` and `pose.y` directly, and pass any
starting pose to `resetOdometry()` in meters.

If you’re building this from Stage 1, put the starter’s two joystick
deadband calls back in `teleopPeriodic()`. We want one model predicting
voltage at the wheels, not a boost at the stick *and* a boost at the wheels.

Import `SimpleMotorFeedforwardMeters` in `components/drivetrain.py`, put the
three gains near the top of that file, and add this in the component’s
`setup()`:

```python
self.feedforward = SimpleMotorFeedforwardMeters(DRIVE_kS, DRIVE_kV, DRIVE_kA)
```

Use the reference’s `_wheelEffort()` method to take a wheel target, run
`self.feedforward.calculate()`, and return the clamped XRP motor effort.

In the component’s `execute()`, keep the obstacle check first. Then
`DifferentialDrive.arcadeDriveIK()` works out how much to ask of each
wheel for your forward and turn inputs. Multiply each wheel’s fraction
by `MAX_SPEED_MPS` (`0.20 m/s` in the reference) to get its target:

```python
wheelFractions = DifferentialDrive.arcadeDriveIK(fwd, -self.rotation, False)
leftTarget = wheelFractions.left * MAX_SPEED_MPS
rightTarget = wheelFractions.right * MAX_SPEED_MPS
self.leftMotor.set(self._wheelEffort(leftTarget))
self.rightMotor.set(self._wheelEffort(rightTarget))
self.drive.feedWatchdog()
```

If your turning wheel targets were both the same, how would the robot ever
turn? The minus sign keeps the steering direction the same as in Stage 1.
`_wheelEffort()` asks the model about **one wheel** and does the
volts-to-effort conversion above. The last line tells the existing
`DifferentialDrive` watchdog that we’ve updated both motors this loop.

**In the Commands version**, the drive command could stop the motors when
interrupted. **Here**, MagicBot clears the stored requests after each
loop, so an enabled loop with no request sends zero. When the robot is
disabled, `execute()` doesn’t run at all: the component’s `on_disable()`
stops the motors directly.

Run the finished project from `Lesson07M/`:

```bash
cd stage2
python -m robotpy sim --xrp
```

1. **Try just the shove.** In `components/drivetrain.py`, set `DRIVE_kV = 0.0`.
   Try several nonzero targets in each direction. They get the same voltage
   magnitude, so more stick doesn’t ask for more voltage yet. If the wheels
   won’t move, raise `DRIVE_kS` a little at a time. Write down the lowest
   voltage that gets them turning. If you measured the starting effort
   instead, multiply it by `6 V`: `0.40` effort gives `2.4 V`.
2. **Add a cruising term.** Try `DRIVE_kV = 2.0`, then try a larger value.
   Does a bigger speed request now give a bigger voltage? What does changing
   `kV` do for the *same* speed request? These are experiment values; the
   finished project includes an example set you can compare against.
3. **See how close your guess was.** In the dashboard, compare
   `drive/left-setpoint` with `drive/left-measured`, then try the right side.
   A *setpoint* is the speed we asked for. The measured value is what the
   wheel really did. Can you get close at two different speeds with the
   same pair of gains?

Here’s the math WPILib is doing with acceleration turned off:

```text
voltage = kS × sign(target velocity) + kV × target velocity
```

`sign()` gives `+1` for forward, `−1` for reverse, and `0` for a zero
target. With `kS = 2.4` and `kV = 2.0`, can you work out why `0.10 m/s`
gets `2.6 V` but `0.20 m/s` gets `2.8 V`?

Ever ask for straight ahead and still end up a little sideways? Two wheels can
get the same voltage and turn at different speeds. One gearbox might drag
more than the other. Our model makes a guess and leaves it there, even when
the dashboard shows the guess was off. In [Lesson 08](../Lesson08C/) we’ll
give the robot a way to notice a mistake and do something about it.
