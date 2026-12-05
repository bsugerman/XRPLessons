# Lesson 07: PID — use feedback to correct error

In [Lesson 06](../Lesson06C/), feedforward used a motor model to predict the
voltage needed for a requested speed. **Feedback** measures what the robot is
actually doing. The starter in this folder drives at the requested effort
until its rangefinder sees an obstacle closer than 0.15 m, then cuts forward
effort. The robot can still coast. Can we use the distance reading to start
slowing down earlier?

## What a PID controller does

A **setpoint** is the value you want; a **measurement** is the value the
sensor reports. WPILib’s `PIDController` calculates `error = setpoint −
measurement`. Each loop, it uses the current and previous errors to compute
an output:

| Term | What it responds to | Example |
|---|---|---|
| P — proportional | The current error | A larger distance error produces a larger output. |
| I — integral | Error accumulated over time | A small error that persists can produce a growing correction. Too much accumulated error can cause overshoot. |
| D — derivative | How quickly the error changes | As the robot approaches a fixed target quickly, the D term can oppose the P term and reduce overshoot. Noisy measurements can make D jump. |

PID doesn’t choose the output units. Your application does. In this lesson
the output becomes a **fraction of forward motor effort**. In Lesson 08,
each wheel’s velocity PID output will be a **voltage correction**.

## Build a virtual bumper

Keep the joystick deadband and replace the starter’s abrupt obstacle check
in [`subsystems/drivetrain.py`](subsystems/drivetrain.py). Put the new rule in
`Drivetrain.arcadeDrive()` so any command using that method gets the same
forward limit.

- At or beyond **0.40 m**, leave the driver’s request alone.
- Between **0.40 m** and the stop region, reduce the maximum forward effort
  as the robot gets closer.
- Set the goal to **0.20 m**, with a **0.04 m** tolerance. Inside the
  tolerance band or closer than the goal, allow zero forward effort.
- Leave reverse and turning available so the driver can back away or turn.

### 1. Create WPILib’s `PIDController`

Add the constants near the top of the drivetrain file or put them in
`constants.py`, as the answer does. We use only P here so we can predict the
result numerically. Across `0.40 − 0.20 = 0.20 m`, we want the magnitude of the
proportional output to go from 1 to 0, so `kP = 1 / 0.20 = 5` per meter.

```python
from wpimath.controller import PIDController

VIRTUAL_BUMPER_MAX = 0.40
VIRTUAL_BUMPER_MIN = 0.20
VIRTUAL_BUMPER_TOL = 0.04
```

In `Drivetrain.__init__()`:

```python
self.virtualBumper = PIDController(
    1.0 / (VIRTUAL_BUMPER_MAX - VIRTUAL_BUMPER_MIN), 0.0, 0.0
)
self.virtualBumper.setSetpoint(VIRTUAL_BUMPER_MIN)
self.virtualBumper.setTolerance(VIRTUAL_BUMPER_TOL)
```

### 2. Turn its output into a forward limit

At `0.30 m`, WPILib calculates `0.20 − 0.30 = −0.10 m`, so the P output
is `−0.50`. Negate it to get a maximum forward effort of `0.50`.
Only apply that cap to a positive forward request. Call `calculate()`
before `atSetpoint()`; the tolerance check uses the most recent calculation.

After applying the joystick deadband in `arcadeDrive()`, replace the abrupt
obstacle check with this:

```python
distance = self.getDistanceToObstacle()
forward_limit = 1.0

if fwd_speed > 0.0 and 0.0 <= distance < VIRTUAL_BUMPER_MAX:
    forward_limit = -self.virtualBumper.calculate(distance)
    if self.virtualBumper.atSetpoint():
        forward_limit = 0.0

    forward_limit = max(0.0, min(1.0, forward_limit))
    fwd_speed = min(fwd_speed, forward_limit)

SmartDashboard.putNumber("drive/forward-limit", forward_limit)
self.drive.arcadeDrive(fwd_speed, -turn_speed, False)
```

The range check skips invalid readings such as `NaN`. `min()` keeps a small
driver request small. Clamping the limit at zero keeps the controller from
commanding reverse if the robot coasts past the goal. A zero forward
command means zero forward effort; it doesn’t guarantee that the robot
instantaneously stops. After creating `DifferentialDrive` in `__init__()`, call
`self.drive.setDeadband(0.0)` so its default deadband doesn’t rescale the
effort a second time.

## Try it

For a straight, full-forward request, predict the cap before you run it:

| Rangefinder reading | Forward effort cap |
|---:|---:|
| 0.40 m | 1.00 |
| 0.35 m | 0.75 |
| 0.30 m | 0.50 |
| 0.25 m | 0.25 |
| 0.23 m | 0.00 (inside tolerance) |
| 0.15 m | 0.00 (past the goal) |

Run your version or compare it with the [finished project](answers/):

```bash
cd answers
python -m robotpy sim --xrp
```

Check `distance` and `drive/forward-limit` while varying the rangefinder
reading. At `0.30 m`, try a small forward request and then full forward. At
`0.23 m`, verify that forward effort is zero and that you can still back up
and turn. To simulate the readings without an XRP, run `python -m robotpy sim`
and set analog input 2 in the simulator (`0.375 V` represents `0.30 m`).
A connected XRP lets you observe how early the robot coasts or stops on your
floor.

## Next: combine prediction and feedback

On the XRP, a small forward effort near the wall may be below the motor’s
breakaway threshold. This exercise leaves that behavior visible: the bumper
uses distance feedback to choose a limit, while the drivetrain still sends
open-loop motor effort. In [Lesson 08](../Lesson08C/), set wheel **speeds**
instead. Lesson 06’s feedforward predicts the voltage, and velocity feedback
corrects what the model missed. The bumper can then limit the speed request
before it reaches the wheel controllers.
