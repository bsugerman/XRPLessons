# Lesson 08: Combine feedforward and PID

This is the same control architecture you’ll use on a full-size FRC robot:
turn a driver or autonomous request into wheel-speed targets, predict the
voltage with feedforward, then correct each wheel with encoder feedback. The
XRP’s dimensions, gains, and motor output interface are specific to the
hardware. The controller structure carries over.

## The problem

Right now the drivetrain does this:

```python
self.leftMotor.set(fwd)
self.rightMotor.set(fwd)
```

`set()` controls **motor effort** (duty cycle), not **wheel speed**.

Two motors with the same power command do not spin at the same speed:

- one gearbox has more friction than the other,
- the battery voltage sags when both motors start,
- the wheels carry different loads,
- the floor is not perfectly uniform.

The result is that the robot curves even when you ask for "straight."

To keep the wheels at their targets, **measure each wheel’s speed and close a
control loop around it**.

---

## The one-sentence answer

> Make teleop and autonomous both ask for **left and right wheel speeds in
> meters per second**, then use a **feedforward + PID** controller on each
> wheel's encoder rate to decide the voltage for that wheel.

Teleop converts joystick values into wheel speeds. Autonomous commands wheel
speeds directly (or uses a distance/heading controller to produce them). Both
paths end in the same per-wheel velocity controller.

---

## The control stack

```text
TELEOP
  joystick
     |
     v
  arcadeDrive(fwd, rot)
     |
     v
  ChassisSpeeds(vx, 0, omega)
     |
     v
  DifferentialDriveKinematics.toWheelSpeeds()
     |
     v
  left and right wheel speeds (m/s)  <---- setWheelSpeeds() <---- AUTONOMOUS
     |
     v
  feedforward + PID, separately for each wheel
     |
     v
  motor voltage requests → XRP: volts → clamped duty → motor.set()
                         → FRC: motor.setVoltage(volts), where supported
```

The important part is the **fork in the middle**. Teleop and autonomous are
just two ways to produce the same kind of request. The velocity controller
does not know or care which mode produced it.

---

## Why feedforward **and** PID?

They do different jobs.

### Feedforward predicts

Reuse [`SimpleMotorFeedforwardMeters` from Lesson 06](../Lesson06C/):

```text
voltage = kS * sign(target_speed) + kV * target_speed
```

- `kS` is the voltage needed to break static friction and start moving.
- `kV` is the voltage needed per meter per second.
- `kA` stays at zero. Acceleration feedforward can come later with
  acceleration profiles.

Feedforward gets you close without waiting for an error to build up. It is
what makes the response quick.

### PID corrects

Reuse [`PIDController` from Lesson 07](../Lesson07C/). A tighter gearbox or
a sagging battery can make a wheel run slower than the feedforward model
predicts. This time the measurement is an **encoder rate in m/s**, and the
gains scale the error into a **voltage correction**:

```text
error = setpoint - measured_speed
```

and adds a correction:

```text
voltage = feedforward(setpoint) + PID(measured_speed, setpoint)
```

- `kP` reacts to the current error.
- `kI` reacts to accumulated error (use it sparingly).
- `kD` reacts to how fast the error is changing.

Use one PID controller per wheel so each corrects its own error. For straight
driving, equal targets should produce closely matched speeds when the targets
are reachable and the gains are tuned. Turning calls for different speeds.

---

## The math for the XRP

The XRP documentation gives us the numbers:

| Quantity | Value |
|---|---|
| Wheel diameter | 60 mm = 0.060 m |
| Wheel circumference | π × 0.060 = 0.1885 m |
| Track width | 155 mm = 0.155 m |
| Encoder counts | 585 per wheel revolution |
| Drive battery | 4 AA cells, about 6 V |

### Encoder distance and speed

```python
distancePerPulse = (math.pi * 0.060) / 585.0  # meters per count
leftEncoder.setDistancePerPulse(distancePerPulse)
rightEncoder.setDistancePerPulse(distancePerPulse)
```

After this, `leftEncoder.getDistance()` is in meters and
`leftEncoder.getRate()` is in meters per second. The XRP encoders count up
when the robot moves forward, so no sign flip is needed.

### Chassis speed to wheel speed

For a differential drive, a chassis request specifies forward speed `vx` in
m/s and turn rate `omega` in rad/s. Positive `vx` is forward; positive `omega`
is counterclockwise in WPILib. Convert that request to wheel speeds as follows:

```text
left_speed  = vx - omega * track_width / 2
right_speed = vx + omega * track_width / 2
```

WPILib does this for you:

```python
wheelSpeeds = kinematics.toWheelSpeeds(ChassisSpeeds(vx, 0, omega))
wheelSpeeds.desaturate(MAX_SPEED_MPS)
```

`desaturate()` matters when the driver holds forward and turn at the same
time. One wheel may be asked for more than the robot can deliver; desaturation
slows both wheels by the same ratio so the turn is preserved.

---

## The code

This folder is the **starting project**. It is complete and runnable, but the
drivetrain is open loop: `setWheelSpeeds()` writes motor duty directly, so the
robot curves. Run it once to see the problem:

```bash
python -m robotpy sim --xrp
```

Then make the edits in this lesson and compare them with the runnable
[`stage1/`](stage1/) reference:

```text
stage1/
├── robot.py
├── robotcontainer.py
├── constants.py
├── commands/
│   ├── arcadedrive.py
│   └── drivedistance.py
└── subsystems/
    └── drivetrain.py
```

Run it with:

```bash
cd stage1
python -m robotpy sim --xrp
```

The public API is deliberately small:

| Method | Used by | Meaning |
|---|---|---|
| `arcadeDrive(fwd, rot)` | teleop | joystick values in `[-1, 1]` |
| `tankDrive(left, right)` | teleop | one joystick per side |
| `drive(vx, omega)` | either | forward m/s and turn rad/s |
| `setWheelSpeeds(left, right)` | autonomous | wheel m/s directly |
| `periodic()` | scheduler | runs the controllers and odometry |
| `stop()` | disable/emergency | zero duty now |

### The control loop

In `subsystems/drivetrain.py`, create one `SimpleMotorFeedforwardMeters` with
the gains from `constants.py`, and create `leftPID` and `rightPID` as separate
`PIDController` instances. Remove the direct motor writes from
`setWheelSpeeds()` so it only stores the targets. Move the motor writes into
`periodic()`, which runs the control loop:

```python
def periodic(self) -> None:
    leftMeasured = self.leftEncoder.getRate()
    rightMeasured = self.rightEncoder.getRate()

    leftOutput = (
        self.feedforward.calculate(self.leftSetpoint)
        + self.leftPID.calculate(leftMeasured, self.leftSetpoint)
    )
    rightOutput = (
        self.feedforward.calculate(self.rightSetpoint)
        + self.rightPID.calculate(rightMeasured, self.rightSetpoint)
    )

    # Volts -> duty cycle for the XRP.
    self.leftMotor.set(_clip(leftOutput / MAX_VOLTAGE, -1.0, 1.0))
    self.rightMotor.set(_clip(rightOutput / MAX_VOLTAGE, -1.0, 1.0))
```

Notice:

- There are **two** PID controllers. Each wheel corrects its own error.
- The PID input is `getRate()` (m/s), not encoder position.
- Sum feedforward and PID in **volts**, then convert once at the motor:
  `duty = clamp(volts / MAX_VOLTAGE, -1.0, 1.0)`.
- The loop runs every scheduler cycle, so the output is refreshed continuously.
- The complete code writes zero effort while disabled. When enabled, a zero
  target gives zero feedforward; PID can still correct a wheel that’s moving.

### Deliver the voltage on the XRP and in FRC

As in Lesson 06, we use `set()` on the XRP. Where the generic WPILib
`MotorController.setVoltage(v)` is available, its default implementation
uses the battery voltage reported by the controller:

```python
set(v / RobotController.getBatteryVoltage())
```

On a roboRIO that is useful: it compensates for battery sag within the voltage
the system can supply. The XRP HAL cannot read the pack voltage, so
`RobotController.getBatteryVoltage()` returns the **12 V fallback**, even
though the four-AA pack is **nominally 6 V**. That means:

```python
motor.setVoltage(6.0)   # -> set(6.0 / 12.0) -> set(0.5)
```

You ask for 6 V and get a 50% duty cycle, about 3 V. The robot feels weak, and
the velocity loop saturates trying to reach a speed it cannot.

So this lesson keeps the math in volts (feedforward and PID are easier to
reason about in volts) and converts to duty at the very last step:

```python
duty = _clip(volts / MAX_VOLTAGE, -1.0, 1.0)
motor.set(duty)
```

The nominal divisor gives an estimate of motor voltage; it does not
compensate for the XRP pack sagging. On the full-size robot, a compatible
motor controller can take the same sum of feedforward volts and PID
correction volts via `motor.setVoltage(volts)`. Calibrate the new gains and
limits for that drivetrain.

### Teleop

```python
def arcadeDrive(self, forward: float, rotation: float, square: bool = False) -> None:
    forward = wpimath.applyDeadband(forward, DEADBAND)
    rotation = wpimath.applyDeadband(rotation, DEADBAND)

    if square:
        forward = forward * abs(forward)
        rotation = rotation * abs(rotation)

    self.drive(
        forward * MAX_SPEED_MPS,
        -rotation * MAX_ANGULAR_SPEED_RADPS,
    )
```

The old code called `DifferentialDrive.arcadeDrive(fwd, -rot)`. That function
writes motor power directly. Do **not** call it anymore; it would bypass the
velocity loop. Everything goes through `drive()` or `setWheelSpeeds()`.

### Autonomous

For a straight drive, ask for equal wheel speeds:

```python
self.drivetrain.setWheelSpeeds(0.15, 0.15)
```

For a turn in place:

```python
self.drivetrain.setWheelSpeeds(-0.2, 0.2)
```

For a chassis velocity:

```python
self.drivetrain.drive(0.15, 0.0)  # 0.15 m/s forward, no turn
```

A distance command should not run its PID directly on the motors. Cascade it:

```text
distance PID -> forward speed setpoint -> wheel velocity PID -> voltage
```

That keeps one velocity controller in charge of the motors and lets the
distance controller think in meters. The same idea works for heading:

```text
heading PID -> turn rate setpoint -> wheel velocity PID -> voltage
```

For a full autonomous path, a path follower such as `LTVUnicycleController`
produces chassis speeds. A follower can feed chassis or wheel requests into
`drive()` or `setWheelSpeeds()`.

---

## Tuning it

Do these in order. Do not tune PID before the mechanical constants are right.

### 1. Check the encoder distance

Push the robot forward by hand exactly 1 meter. `getLeftDistanceMeters()` and
`getRightDistanceMeters()` should both read about `1.0`.

If they do not, check the wheel diameter and the 585 counts/rev. A wrong
`distancePerPulse` makes every speed and odometry number wrong.

### 2. Check the encoder direction

Push the robot forward by hand. Both `getRate()` values should be **positive**.
The XRP docs say the encoders count up when moving forward, so this should
already be true. If one is negative, call `setReverseDirection(True)` on that
encoder.

### 3. Measure the real maximum speed

Record each wheel’s steady-state `getRate()` at full effort. The slower
wheel’s measured maximum is an upper bound for `MAX_SPEED_MPS`. Leave room
below it for the controller to correct disturbances; see the next step.

A rough starting point from the motor rating is:

```text
90 RPM at 4.5 V -> about 0.28 m/s
```

A simple extrapolation gives about `0.38 m/s` at 6 V before load. The
reference caps requests at `0.30 m/s`; this is not a promise that both wheels
can track that speed. Start the exercise with a lower target.

### 4. Set the feedforward gains

Start with:

```python
DRIVE_kS = 2.4   # volts to just start moving (measure this!)
DRIVE_kV = 15.0  # volts per m/s
DRIVE_kA = 0.0
```

As in Lesson 06 Stage 2, `kS` is in **volts**. Stage 1’s `apply_ks()` used
`0.5` to mean 50% effort. Here `0.5` means half a volt, or about 8% effort,
which may be too little to overcome static friction.

If `kS` is too low, the robot has a **low-speed dead zone**. The symptom is
easy to recognize: drive forward and turn a little, and the inner wheel stops
instead of turning slowly. The outer wheel gets a large setpoint and moves;
the inner wheel gets a small setpoint, the feedforward asks for less than the
breakaway voltage, and the motor stalls if the PID correction is too small
to make up the difference.

To measure `kS`, run the robot with a temporary open-loop test:

```python
for duty in [0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45]:
    self.leftMotor.set(duty)
    self.rightMotor.set(duty)
    # hold each value for a second and watch for the first movement
```

The first duty where the robot starts to move is the breakaway fraction.
Convert it to volts:

```text
kS = breakaway_duty * MAX_VOLTAGE
```

For example, on the reference robot the wheels first turned at `0.40` duty, so
`kS = 0.40 * 6.0 = 2.4 V`. Set `DRIVE_kS` to your own measured value. Any
nonzero setpoint now gets at least the breakaway voltage, so the inner wheel
can keep turning during a gentle turn.

`kV` is the slope of voltage versus steady speed. Measure two steady speeds
in the same direction at different known efforts. Convert the efforts to
estimated motor volts and divide the voltage difference by the speed
difference:

```text
kV ≈ (volts_2 − volts_1) / (speed_2 − speed_1)
```

Using a difference accounts for the static voltage offset. Keep `kA = 0`.

**Leave headroom for feedback.** With the reference gains, the model already
asks for `2.4 + 15 × 0.15 = 4.65 V` at `0.15 m/s`, leaving about `1.35 V`
before the nominal limit. At `0.30 m/s`, it asks for `6.9 V` before PID adds
anything. The output saturates at full effort, and PID can’t ask for more.
Use a moderate target such as `0.15 m/s` to compare the controllers. For your
drivetrain, use your measured gains and reduce `MAX_SPEED_MPS` if the target
you want leaves too little room for correction.

### 5. Tune the velocity PID

Start with:

```python
DRIVE_kP = 3.0
DRIVE_kI = 0.0
DRIVE_kD = 0.0
```

Command `0.15 m/s` on both wheels and watch:

```text
drive/left-setpoint
drive/left-measured
drive/right-setpoint
drive/right-measured
drive/left-voltage
drive/right-voltage
```

The voltage channels show the requests before clamping. Increase `kP` until
the measured speeds track the target closely without oscillating. If a small
steady-state error remains, add a very small `kI`
(such as `0.1` to `0.5`) and keep an eye on windup. Most XRP setups do not
need `kD`.

### 6. Prove that the wheels match

Command equal setpoints:

```python
self.drivetrain.setWheelSpeeds(0.15, 0.15)
```

To check the math in simulation, give one simulated encoder a lower rate
while keeping the targets equal. That wheel should get the larger voltage
request. Try producing the same targets from the joystick and from an
autonomous command: both go through the same loop. On an XRP, compare the
steady speeds from both encoders. If one wheel consistently lags, check for
voltage saturation and mechanical drag before adding more gain.

---

## What about gyro heading correction?

Equal wheel speeds remove the main cause of curving, but they cannot fix
everything:

- the wheels may have slightly different effective diameters,
- one wheel may slip,
- the robot may be pushed.

If the robot still drifts, add a **heading loop** on top of the velocity
loop:

```text
desired heading -> heading PID -> small turn rate -> wheel speeds
```

Use the gyro only while the driver is not commanding a turn. Do not fight the
driver: when the turn stick is nonzero, the driver's turn command wins.

A path follower does this automatically. For simple teleop, a small heading
PID is enough.

Do not "fix" drift by adding a constant to one motor. That only works at one
speed, one battery voltage, and one floor.

---

## Common mistakes

| Mistake | What happens | Fix |
|---|---|---|
| Sending the joystick straight to `motor.set()` | still open-loop; speed varies with battery and friction | run FF + PID, then use `set()` only for the final duty |
| Using generic `setVoltage()` on the XRP | the 12 V fallback makes the duty about half what a nominal 6 V pack needs | divide by 6 V, clamp the duty, and call `set()` |
| `kS` too small | the inner wheel stalls during a gentle turn | measure the breakaway voltage and set `kS` in volts |
| Forgetting `setDistancePerPulse()` | `getRate()` is counts/s, not m/s; every gain is wrong | set it from wheel diameter and 585 counts/rev |
| Using one PID for both wheels | the wheels share controller state instead of correcting their own errors | one PID per wheel |
| Running a distance PID directly on voltage | two controllers fight each other | cascade: distance -> speed -> voltage |
| Calling `DifferentialDrive.arcadeDrive()` | bypasses the velocity loop | call `drive()` or `setWheelSpeeds()` |
| Too much `kI` | slow oscillation and windup | start at `kI = 0`, add very little |
| Not clamping the output | a bad gain can command a huge duty | clamp to `[-1, 1]` |
| Mixing inches and meters | odometry and kinematics disagree | use meters everywhere |
| Not stopping on disable | motors keep the last duty | write zero duty in `stop()` / `on_disable()` |

---

## Summary

The XRP and full-size FRC robot use the same velocity-control architecture:

1. Convert every request (joystick, command, path) into left and right wheel
   speeds in meters per second.
2. Compute feedforward voltage for each wheel's target speed.
3. Add a PID correction from that wheel's encoder rate.
4. Deliver the voltage: convert and clamp to XRP duty cycle; use
   `setVoltage(volts)` on a compatible full-size controller.
5. Update odometry from encoder distance and gyro heading.

Teleop and autonomous then differ only in **how they produce the wheel speed
request**. For straight driving, the same controllers keep the wheels close
to the same speed whether a human or a command is driving.

---

## Stage 2 (optional): bring back the virtual bumper

In Lesson 07 you added a virtual bumper so the robot would stop short of a
wall. That code lived in `arcadeDrive()` and worked in **duty-cycle** units.
Now that the drivetrain controls **wheel speed**, the bumper has to move to the
new layer. The behavior you want is the same:

- leave the request unchanged at `0.4 m` and farther away,
- progressively lower the forward speed cap as the robot approaches the
  tolerance band,
- cap forward speed at zero inside the tolerance band (`0.2 ± 0.04 m`) and
  closer.

### Put it at the forward-speed choke point

The right place is the start of `drive()`, before the kinematics:

```text
arcadeDrive() ──┐
                ├──> drive(vx, omega) ──> kinematics ──> setWheelSpeeds()
DriveDistance()─┘          ^
                           |
                    virtual bumper limits vx
```

Why here:

- `drive()` is the last point where a **forward speed** still exists. After
  the kinematics you only have left and right wheel speeds.
- If you put it in `arcadeDrive()`, autonomous bypasses it.
- If you put it in `setWheelSpeeds()`, you end up limiting the *inside* wheel
  during a turn even when the robot is not driving at the wall, because a
  wheel speed is not a forward speed.

Leave `setWheelSpeeds()` as the raw entry point. A command that really needs
to ignore the bumper can call it directly. `tankDrive()` converts its two
wheel requests into a forward speed and turn rate before calling `drive()`, so
it gets the bumper too.

### The units changed

In Lesson 07 the bumper produced a cap in `[0, 1]` for forward motor effort.
Here the request is in **meters per second**, so scale the output:

```text
limit_mps = -virtualBumper.calculate(distance) * MAX_SPEED_MPS
```

Do not skip the `* MAX_SPEED_MPS`. With `kP = 1 / (MAX - MIN) = 5`, the raw
PID output is `-1.0` at `VIRTUAL_BUMPER_MAX`. If you treat the negated
`1.0` as `1 m/s`, the limit stays clipped at `MAX_SPEED_MPS` until the robot
is much closer than `0.4 m`, and the ramp starts late.

### Keep the sign flip

`PIDController` computes `error = setpoint - measurement`, and the setpoint is
`VIRTUAL_BUMPER_MIN`. Farther away means a negative error, so negate the
result. Without the negation the ramp would be negative and clamped to zero
throughout the warning zone.

### The tolerance hold matters more now

Inside the tolerance band, force the limit to zero, exactly like Lesson 07's
`atSetpoint()` branch.

In Lesson 07 a small effort could be too low to break static friction. Here
even a small positive speed target such as `0.05 m/s` gets the model’s `kS`
voltage, so the robot may creep if you omit the tolerance check.

Two details:

- Call `calculate()` **before** `atSetpoint()`. `atSetpoint()` reports the
  result of the last calculation.
- Give the bumper its **own** `PIDController`. Do not reuse either wheel's
  PID.

### Only slow down, never speed up

The bumper uses distance feedback to calculate a limit. Take the smaller
of the requested forward speed and the bumper’s limit. It should never add
speed when the driver is barely touching the stick.

For reverse, leave the request alone: the front rangefinder should not stop
the robot from backing away from the wall.

A simple rule:

- if the forward request is positive, return the smaller of the request and
  the limit;
- otherwise return the request unchanged.

### Do not let it reverse the robot

As in Lesson 07, clamp the limit at zero if the robot coasts past
`VIRTUAL_BUMPER_MIN`. The bumper can remove a forward request; backing out
requires a request from the driver or a command.

### Constants

Reuse the Lesson 07 names:

- `VIRTUAL_BUMPER_MAX = 0.4`
- `VIRTUAL_BUMPER_MIN = 0.2`
- `VIRTUAL_BUMPER_TOL = 0.04`
- `VIRTUAL_BUMPER_I = 0.0`
- `VIRTUAL_BUMPER_D = 0.0`

Do not add `VIRTUAL_BUMPER_P`; the code computes `1 / (MAX - MIN)` so the ramp
hits full speed at `MAX` and zero at `MIN`. And do not reuse `DRIVE_kS` for the
bumper. `DRIVE_kS` is in volts; the bumper gain maps meters to a fraction
before you scale that fraction to m/s.

### Guard the sensor

`getDistanceToObstacle()` returns `nan` beyond `0.5 m`, and
`VIRTUAL_BUMPER_MAX` is `0.4 m`. Only use readings that pass
`0.0 <= distance < VIRTUAL_BUMPER_MAX`. `NaN` fails that check and never
reaches the PID.

### Autonomous

Change `DriveDistance` to request a chassis speed instead of wheel speeds:
call `drive(speed, 0.0)` rather than `setWheelSpeeds(speed, speed)`. With zero
turn the wheel speeds are the same, but now the bumper sees the request and
can slow it.

One consequence: if a wall is in the way, the command may never reach its
distance and `isFinished()` will not fire. Add a timeout or a "no progress"
check so autonomous cannot hang forever. The reference uses a timeout of about
twice the expected travel time plus one second. That interaction is the point
of the exercise: the safety layer is allowed to override the command.

### Test it

1. Put a wall at about `0.4 m` and drive forward at full stick. The robot
   should slow smoothly, not stop abruptly.
2. At about `0.2 m` it should stop. Watch `drive/left-setpoint`,
   `drive/right-setpoint`, and `drive/forward-limit` go to zero inside the
   band.
3. Set it at `0.21 m` and push the stick forward. It should not drive forward.
4. Back away with the stick. Reverse should be unrestricted.
5. Turn in place near the wall. Rotation should still work; only forward
   motion is limited.
6. Drive at an angle toward the wall. It should slow but keep turning.

If it chatters at the band edge, widen `VIRTUAL_BUMPER_TOL` slightly or add a
little hysteresis. If it stops too early, check that you scaled by
`MAX_SPEED_MPS` exactly once.

### The answer

The finished stage-2 drivetrain, with the bumper ported into `drive()`, is in
[`stage2/`](stage2/). Compare your `subsystems/drivetrain.py` and
`constants.py` against it when you are done.
