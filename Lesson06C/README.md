# Lesson 06: Feedforward — model the motor

## What carries over to a full-size FRC robot?

The XRP is a simplified robot for learning the same control ideas you’ll use in
FRC. Its small motors, gearing, friction, and nominal 6 V battery pack are
specific to the XRP. A full-size robot needs its own measured gains and may
deliver voltage through a different motor controller interface. The feedforward
model carries over: given a requested motion, calculate the voltage you expect
it to take.

## Stage 1: Get past static friction

Push the stick a little and the XRP’s motors may whine without moving. You’re
hearing the motor respond to the pulses from pulse-width modulation (PWM), but
the effort is too small to overcome static friction. Try the starting project
in `Lesson06C/`, which uses [Lesson 02’s command-based layout](../Lesson02/):

```bash
python -m robotpy sim --xrp
```

Use a connected XRP to observe the whine and find the smallest effort that
starts the wheels. The starter already has a joystick deadband, arm button,
and simple obstacle stop. `RobotContainer` supplies the joystick axes;
`ArcadeDrive.execute()` in [`commands/arcadedrive.py`](commands/arcadedrive.py)
applies the deadband and calls the drivetrain.

Add `import math`, `kS = 0.5` as a starting value, and this helper to
`commands/arcadedrive.py`. In Stage 1, `kS` is an **effort fraction**: `0.5`
means 50% duty cycle. The helper keeps zero at zero and maps any other input
to at least `kS`, preserving its sign.

```python
def apply_ks(speed: float, ks: float = kS) -> float:
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)
```

Try calling `apply_ks(fwd)` and `apply_ks(rot)` on the two axes after deadband.
What happens when the stick points almost straight forward? For example, a
small nonzero turn of `0.1` after deadband jumps to `0.55` with `kS = 0.5`.
The driver's slight turn becomes a much sharper one.

Instead, use the two axes as a vector. Apply deadband and `kS` to its length,
then multiply both axes by the same factor to preserve the ratio between them:

```python
def feedforward(
    fwd: float, turn: float, ks: float = kS, deadband: float = DEADBAND
) -> tuple[float, float]:
    magnitude = math.hypot(fwd, turn)
    if magnitude <= deadband:
        return 0.0, 0.0

    norm_mag = min((magnitude - deadband) / (1.0 - deadband), 1.0)
    scale_factor = apply_ks(norm_mag, ks) / magnitude
    return fwd * scale_factor, turn * scale_factor
```

Replace the two per-axis deadband calls in `ArcadeDrive.execute()` with:

```python
    def execute(self) -> None:
        fwd, rot = feedforward(self.forward(), self.rotation())
        self.drive.arcadeDrive(fwd, rot)
```

The finished [Stage 1 project](stage1/) uses this helper. Try a small stick
movement, then push almost straight forward again. This stage shapes joystick
input; it doesn’t model how fast a wheel will spin.

## Stage 2: Using WPILib’s Feedforward Controller

By the end of this exercise, you should be able to:

1. Use WPILib’s `SimpleMotorFeedforwardMeters` to calculate feedforward voltage.
2. Explain what static friction (`kS`), velocity (`kV`), and acceleration (`kA`)
   contribute to the motor model.
3. Distinguish a voltage request from a normalized motor effort.
4. Convert the model’s voltage to an effort between `-1.0` and `+1.0` for the XRP.

### Part 1: Replace our homemade feedforward

In Stage 1, `kS` gave a nonzero request enough effort to start the motor. Now
give WPILib a wheel velocity target and let it calculate the voltage. Try this
in a Python session first; no connected robot is needed:

```python
from wpimath.controller import SimpleMotorFeedforwardMeters

kS = 1.0  # Example volts; replace with your measured breakaway voltage.
kV = 0.0
kA = 0.0
feedforward = SimpleMotorFeedforwardMeters(kS, kV, kA)

target_velocity = 0.10  # m/s
voltage = feedforward.calculate(target_velocity)
print(voltage)  # V
```

**Experiment:** Try `-0.20`, `-0.10`, `0.0`, `0.10`, and `0.20` m/s. Predict
the voltage before running the calculation. A zero target gives zero volts.
A nonzero target gives `+kS` or `-kS`, whatever its magnitude, because `kV` and
`kA` are zero. This is the same breakaway idea as Stage 1, but Stage 1 also
ramped up effort with stick magnitude. There is no speed-proportional term
in this model yet.

### Part 2: Convert voltage to XRP motor effort

Starting from your Stage 1 project, restore the starter’s joystick deadband
in `ArcadeDrive.execute()`. You’re moving friction compensation to
`Drivetrain`, where it can operate on a wheel-speed target.

`calculate()` returns **volts**. `XRPMotor.set()` takes a normalized effort
(a duty cycle), where `-1.0` and `+1.0` mean full reverse and full forward.
On the XRP we divide the voltage request by the pack’s **nominal 6 V** and
clamp the result:

| Feedforward voltage | XRP motor effort |
|---|---:|
| +6 V | +1.0 |
| +3 V | +0.5 |
| +1 V | +0.167 |
| 0 V | 0 |
| −1 V | −0.167 |
| −3 V | −0.5 |
| −6 V | −1.0 |

```python
MAX_VOLTAGE = 6.0
voltage = feedforward.calculate(target_velocity)
effort = max(-1.0, min(1.0, voltage / MAX_VOLTAGE))
left_motor.set(effort)
right_motor.set(effort)
```

This example applies the same target to both sides for straight driving. The
right motor is already inverted in the drivetrain because it is mounted
opposite the left motor.

To keep arcade steering, use `DifferentialDrive.arcadeDriveIK(fwd, -rot,
False)` in `Drivetrain.arcadeDrive()` in place of the call that writes effort
directly. Multiply its `left` and `right` fractions by `MAX_SPEED_MPS` to get
two wheel targets in m/s. Calculate and convert the voltage separately for
each target. Keep the obstacle check before mixing so it can still block
forward motion.

**Why 6 V if WPILib reports 12 V?** The XRP HAL cannot read the actual pack
voltage. `RobotController.getBatteryVoltage()` reports a **12 V fallback**.
Where the RobotPy XRP API exposes the generic `setVoltage()`, that method
would divide by 12: a 6 V request would become 50% effort, roughly 3 V
from a fresh 6 V pack. Use `set(effort)` with the explicit nominal 6 V divisor.
This is an estimate; it does not compensate for the XRP pack sagging.

On a **full-size FRC robot**, with a controller that supports voltage commands,
you can replace `motor.set(effort)` with:

```python
motor.setVoltage(voltage)
```

The feedforward calculation stays the same. Only the hardware interface changes.

**Experiment:** Run the XRP with several positive and negative targets with
`kV = 0`. They should produce the same effort for each direction. If the
wheels don’t start at the example `kS`, find the breakaway effort on your robot.
For example, `0.40` effort on a nominal 6 V pack gives `kS = 2.4 V`. Compare
the stick response with Stage 1, and check that a target of zero commands zero
effort and a request beyond ±6 V is clamped.

### Part 3: Extend the feedforward model

Keep `kA = 0.0` and try a nonzero `kV`:

```python
kV = 2.0  # Example volts per (m/s); experiment with this value.
feedforward = SimpleMotorFeedforwardMeters(kS, kV, kA)
```

```text
voltage = kS × sign(target velocity) + kV × target velocity
```

`kS` is the voltage to get past static friction. `kV` is the additional
voltage per m/s needed to maintain speed. `kA` would add voltage for a
requested acceleration. We leave it at zero through Lessons 6–8 and return
to it once we can plan velocity setpoints with acceleration profiles.

**Experiment:** Increase `kV`, then decrease it. How does that affect the
voltage for the same target? How does driving compare with `kV = 0` and with
Stage 1? Try a few steady targets, compare `drive/left-setpoint` and
`drive/right-setpoint` with `drive/left-measured` and `drive/right-measured`,
and see how close you can get by adjusting `kS` and `kV`. The values from the
calculation exercise are starting examples, not calibrated gains.

### Run and compare the finished project

```bash
cd stage2
python -m robotpy sim --xrp
```

The [Stage 2 drivetrain](stage2/subsystems/drivetrain.py) keeps the joystick
deadband in `ArcadeDrive`, mixes forward and turn into left and right wheel
targets in m/s, and applies the WPILib feedforward and voltage conversion to
each wheel. The encoders let you observe the resulting speeds; their readings
don’t change the output yet. Without an XRP connected, run
`python -m robotpy sim` to check the calculation, clamping, and sign.
Use a connected XRP to measure real breakaway effort and speed.

Even when the model is close, equal wheel targets can give different measured
speeds. [Lesson 07](../Lesson07C/) introduces feedback with `PIDController`;
[Lesson 08](../Lesson08C/) uses that feedback to correct each wheel’s speed.
