# Lesson 06C: This drive kind of sucks, doesn't it? 

Push the joystick a tiny bit. Hear that high-pitched whine? Now push a little
more. Still nothing. A little more and—there it goes! You asked for a tiny
turn and the robot tried to leave the room. Can we make that first bit of
joystick travel actually do something?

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

From `Lesson06C/`, run the starter with an XRP connected:

```bash
python -m robotpy sim --xrp
```

Look at the values reported in the simulation for the controller as you push it:

![controller values](images/joystick.png)

Try a slow turn. How far do you have to move the stick before the robot
starts to turn? Compare that with pushing straight ahead. If you’re working
without a robot, `python -m robotpy sim` starts the simulator; you can check
the numbers there, but you’ll need the XRP to hear the whine and feel the
change.

### Where does the joystick number go?

Open [`commands/arcadedrive.py`](commands/arcadedrive.py). Whenever the
driver’s command runs, `execute()` reads the forward and turn axes. It
applies a **deadband**, ignoring tiny stick movements near center so the robot
doesn’t drift when you let go. Then it hands both numbers to the drivetrain.
That’s a good spot to try our first fix.

Add `import math` at the top and put `kS = 0.5` next to `DEADBAND`. Here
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

Try changing the last line of `execute()` to
`self.drive.arcadeDrive(apply_ks(fwd), apply_ks(rot))`. Now push almost
straight ahead. With `kS = 0.5`, a little turn request of `0.10` *after
deadband* becomes `0.55`. That’s a lot of turning for a thumb that’s barely
off-center.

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

Replace `execute()` with the version below. Pass in the raw axes this time:
the helper already handles the deadband.

```python
    def execute(self) -> None:
        fwd, rot = feedforward(self.forward(), self.rotation())
        self.drive.arcadeDrive(fwd, rot)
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

In [the Stage 2 drivetrain](stage2/subsystems/drivetrain.py), the call to
`DifferentialDrive.arcadeDriveIK()` works out how much to ask of each wheel
for your forward and turn inputs. Multiply each wheel’s fraction by
`MAX_SPEED_MPS` to get its target in meters per second. (If your turning
wheel targets were both the same, how would the robot ever turn?) Then
`_wheelEffort()` calculates and converts the voltage for that wheel. If
you’re building this from your Stage 1 project, restore the starter’s
joystick deadband in `ArcadeDrive.execute()`: the drivetrain now handles
the model instead of boosting the joystick inputs.

Run the finished project from `Lesson06C/`:

```bash
cd stage2
python -m robotpy sim --xrp
```

1. **Try just the shove.** In `subsystems/drivetrain.py`, set `DRIVE_kV = 0.0`.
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
the dashboard shows the guess was off. In [Lesson 07](../Lesson07C/) we’ll
give the robot a way to notice a mistake and do something about it.
