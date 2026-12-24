# Lesson 09C: Why won’t this thing drive straight?

Pick a spot across the floor. Point the XRP at it, push the stick straight
forward, and see where it ends up. If it drifts, check your thumb first.
Then look at the two wheels. They can get the same motor command and
still turn at different speeds. One gearbox might be a little tighter,
or one wheel might be rolling over a rough patch of floor. The wheel that
gets ahead takes the robot with it.

Imagine two people rowing a canoe. If one paddle is doing more work, the
canoe curves. The XRP has two paddles too. They’re just round and a lot
noisier.

In this lesson we’ll stop giving both motors the same shove and hoping for
the best. We’ll ask each wheel to move at a particular speed, check how fast
it actually moves, and give that wheel more or less voltage as needed. This
is the same setup you’ll use on a full-size FRC robot.

## First, catch it in the act

From `Lesson09C/`, run the starter on a connected XRP:

```bash
python -m robotpy sim --xrp
```

On the dashboard, look at `drive/left-setpoint` and `drive/right-setpoint`:
those are the speeds we’re asking for. Then look at `drive/left-measured`
and `drive/right-measured`: those are the speeds the **encoders** report.
An encoder counts little steps as each wheel turns. Try driving straight.
Can you get the same two targets and different measured speeds?

The starter turns a speed request into an effort and calls `motor.set()`.
That tells the motor how hard to try. The code reads the encoders for the
dashboard but never uses those readings to change the effort. That’s called
**open loop**. To check the calculations without an XRP, run
`python -m robotpy sim`; the starter doesn’t simulate how fast a real wheel
will spin on your floor.

## Stage 1: Make each wheel keep up

### Who does what: feedforward and PID

Suppose we want both wheels to roll at `0.15 m/s`, or about 15 cm in one
second. The [Lesson 07](../Lesson07C/) motor model might guess that each
wheel needs `4.65 V`. Give them that voltage right away. That’s
**feedforward**: a good guess based on the speed we asked for.

Now suppose the left wheel is moving at `0.10 m/s` and the right wheel is
already at `0.15 m/s`. Which needs more voltage? Only the left. In
[Lesson 08](../Lesson08C/) we used distance to work out how far we were
from a goal. Here we use speed: the left wheel is `0.05 m/s` too slow, the
right wheel is right on target. Give each wheel its own `PIDController`
so each one can fix its own mistake:

```text
speed error = target speed − measured speed
voltage to send = feedforward voltage + PID correction voltage
```

If the left wheel is too fast next time, its correction goes negative and
takes away some voltage. Every time we read the encoders, we can adjust
again. That’s a **closed loop**: the result comes back around and changes
what we do next.

### The driver and autonomous both make the same kind of request

**Teleop** is when you drive with the joystick. **Autonomous** is when
the code drives on its own. Imagine both asking for straight ahead at
`0.15 m/s`. We shouldn’t need two different ways to make the wheels do it:

```text
Joystick → arcadeDrive() → drive() → figure out left and right speeds
                                                ↓
Autonomous command ───────────────→ setWheelSpeeds() stores the targets
                                                ↓
                           periodic() runs feedforward + PID for each wheel
                                                ↓
                                     send the voltage to the motors
```

Once the targets are set, the wheel controllers don’t need to know who
asked. The `DriveDistance` command uses its own PID to decide *how fast to
go* based on how much distance is left. The wheel controllers decide
*how many volts to send*. Think of the distance command as someone saying
“walk a little slower, we’re almost there,” not someone grabbing your shoes.

### Before we do the math, make the sensor speak meters

Here are the XRP numbers already in [`constants.py`](constants.py):

| What are we measuring? | XRP value |
|---|---|
| Wheel diameter (across one wheel) | `0.060 m` |
| Wheel circumference (once around) | `π × 0.060 ≈ 0.1885 m` |
| Track width (center of left wheel to center of right wheel) | `0.155 m` |
| Encoder counts for one full wheel turn | `585` |
| Battery pack (four AA cells) | About `6 V` |

Put a mark on the tire and roll the robot until the mark comes back to
where it started. In one turn the robot travels one circumference, and
the encoder counts 585 steps. Divide the distance by the number of steps
and tell WPILib how much ground each step represents:

```python
distancePerPulse = math.pi * 0.060 / 585.0
leftEncoder.setDistancePerPulse(distancePerPulse)
rightEncoder.setDistancePerPulse(distancePerPulse)
```

The starter already does this. Now `getDistance()` means meters traveled
and `getRate()` means meters per second right now. The speed loop needs
`getRate()`. Giving it distance would be like looking at your bike’s trip
distance to find out whether you’re pedaling too fast.

### 1. Give each wheel a controller

Open [`subsystems/drivetrain.py`](subsystems/drivetrain.py). The `TODO`
in `__init__()` is where we’ll set up the tools. In `constants.py`, start
with these example gains that worked on my robot. We’ll check them on the robot later:

```python
DRIVE_kS = 2.4                # Volts to get the wheel moving
DRIVE_kV = 15.0               # Extra volts per (m/s) of target speed
DRIVE_kA = 0.0                # Save acceleration for a later lesson
DRIVE_kP = 3.0                # Volts of correction per (m/s) of error
DRIVE_kI = 0.0
DRIVE_kD = 0.0
DRIVE_TOLERANCE_MPS = 0.02     # "Close enough" for a PID tolerance check
```

Add `from wpimath.controller import PIDController, SimpleMotorFeedforwardMeters`
at the top, then add this in `__init__()`:

```python
self.feedforward = SimpleMotorFeedforwardMeters(
    k.DRIVE_kS, k.DRIVE_kV, k.DRIVE_kA
)
self.left_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
self.right_wheel_pid = PIDController(k.DRIVE_kP, k.DRIVE_kI, k.DRIVE_kD)
self.left_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)
self.right_wheel_pid.setTolerance(k.DRIVE_TOLERANCE_MPS)
```

Why one feedforward object and two PID objects? We’re using the same motor
model on both sides, and that model only needs the target we hand it. PID
keeps track of errors, including previous ones if we turn on I or D. The
left wheel’s errors belong to the left wheel. Imagine getting your friend’s
quiz corrections instead of your own.

### 2. Let the loop write to the motors

The starter already reads both encoders in `periodic()`. Just after those
reads, add the calculation below. WPILib calls `periodic()` about every
20 milliseconds, so each wheel gets fresh instructions many times a second.

```python
if wpilib.DriverStation.isEnabled():
    leftOutput = (
        self.feedforward.calculate(self.leftSetpoint)
        + self.left_wheel_pid.calculate(leftMeasured, self.leftSetpoint)
    )
    rightOutput = (
        self.feedforward.calculate(self.rightSetpoint)
        + self.right_wheel_pid.calculate(rightMeasured, self.rightSetpoint)
    )
    self.leftMotor.set(_clip(leftOutput / k.MAX_VOLTAGE, -1.0, 1.0))
    self.rightMotor.set(_clip(rightOutput / k.MAX_VOLTAGE, -1.0, 1.0))
else:
    leftOutput = 0.0
    rightOutput = 0.0
    self.leftMotor.set(0.0)
    self.rightMotor.set(0.0)
```

Keep the dashboard updates and the code that tracks where the robot is from
its sensors (called **odometry**). See the reference for the
`drive/left-voltage` and `drive/right-voltage` dashboard lines. They show
what the controllers ask for *before* clamping, which will be handy in a
minute.

Remove the two `motor.set()` lines from `setWheelSpeeds()` so it only
stores targets. We want one place making motor decisions. In `stop()`,
reset both PID controllers after setting the speed targets to zero, and
leave the immediate zero-effort motor writes in place. The loop also
commands zero effort while the robot is disabled. When enabled, a target
of zero gives zero feedforward, but PID can still tell a moving wheel to
slow down.

### 3. Teach `drive()` how to turn

Try turning a shopping cart to the left. The outside wheel on the right
has to roll farther in the same time, so it needs to move faster. On the
XRP, WPILib can work out how much faster. It needs the track width and
two things about how we want the whole robot to move:

- Forward speed in **meters per second**. Positive means forward.
- Turning speed in **radians per second**. A radian is a unit of angle;
  one full turn is about `6.28` radians. Positive means counterclockwise
  in WPILib (a left turn when looking down at the robot).

Add `DifferentialDriveKinematics` to the existing imports from
`wpimath.kinematics`, then add
`self.kinematics = DifferentialDriveKinematics(k.TRACK_WIDTH_M)` in
`__init__()`. *Kinematics* here just means the math that turns a request
for the whole robot (the **chassis**) into a request for each wheel.
Replace the starter’s wheel-speed calculations inside `drive()` with:

```python
wheelSpeeds = self.kinematics.toWheelSpeeds(
    ChassisSpeeds(forwardMetersPerSecond, 0.0, turnRadiansPerSecond)
)
wheelSpeeds.desaturate(k.MAX_SPEED_MPS)
self.setWheelSpeeds(wheelSpeeds.left, wheelSpeeds.right)
```

The middle `0.0` is sideways speed. This robot doesn’t slide sideways on
purpose. `desaturate()` handles the case where a tight turn at full stick
asks too much of one wheel. It scales **both** targets down by the same
ratio. For instance, if you ask for `0.20` and `0.40 m/s`, and the limit is
`0.30 m/s`, the two targets become `0.15` and `0.30`. The robot slows down
without losing that two-to-one turning ratio.

`arcadeDrive()` already scales the joystick values into these units.
It flips the sign on rotation because pushing the stick right asks for
a right turn, while WPILib’s positive turn is left. The other drive
option, `tankDrive()`, lets you ask for one speed per side.

## Try the finished version, then tune yours

Try running your code. If it burps, compare your work with the [Stage 1 reference](stage1/). 

Now it's time to tune. 

### Check the ruler before changing the gains

1. **Check the distance.** Roll the robot forward exactly one meter by
   hand. Each encoder should report about one meter. If you’re off by
   a lot, check `DISTANCE_PER_PULSE_M` before changing PID. No amount of
   clever wheel control can fix a ruler with the wrong units.
2. **Check the direction.** Both encoder rates should be positive while
   you roll forward. The XRP code expects this already. If a reading is
   negative, check the encoder direction before you run the loop; otherwise
   speeding up can make the controller think the wheel is falling behind.
3. **Find a speed both wheels can reach.** Measure both rates at full
   effort with the starter. The slower wheel sets the upper bound.
   `MAX_SPEED_MPS = 0.30` in the reference is a limit on what we’ll ask
   for, not a promise about what the robot can do. Try `0.15 m/s` first.

### Make a good guess, then let PID help

**First, get the feedforward close.** Measure what gets the wheels
rolling, like you did in Lesson 07. If it takes `0.40` effort (meaning
a value of 0.4 from the controller on the dashboard), that’s about
`0.40 × 6 V = 2.4 V` for `kS`. For `kV`, try two different steady speeds
in the same direction and record the effort (converted to volts) at each.
Divide the change in volts by the change in speed. That tells you how
many more volts it took for each extra meter per second.

**Leave room for a correction.** With the example gains, asking for
`0.15 m/s` gets a feedforward guess of `2.4 + 15 × 0.15 = 4.65 V`. That
leaves about `1.35 V` on a nominal 6 V pack for PID to add if it needs to.
At `0.30 m/s` the guess is already `6.9 V`. If the motor is already at
full effort, it can’t try any harder. That’s called **saturation**.
If you see it in the dashboard, check your gains and try a lower speed
limit instead of just cranking up `kP`.

**Then watch PID fix what’s left.** Try equal targets of `0.15 m/s`:

```python
self.drivetrain.setWheelSpeeds(0.15, 0.15)
```

Watch `drive/left-setpoint` next to `drive/left-measured` and do the same
for the right side. Which wheel gets more voltage when it falls behind?
In simulation, give one encoder a lower rate and check
`drive/left-voltage` and `drive/right-voltage`. On the XRP, look for two
measured speeds that settle close to the targets. If they keep jumping
above and below, try less `kP`; if they’re slow to catch up and there’s
voltage to spare, try a little more. Change one thing at a time so you know
which change mattered.

Start with `I` and `D` off. If a small speed error sticks around after you’ve
checked your feedforward, you can try a tiny `kI` and watch for the windup
from Lesson 08. You don’t need to use all three letters just because PID
came with them.

Try getting the same wheel targets from the joystick and from autonomous.
You can also use `self.drivetrain.drive(0.15, 0.0)` to ask for the same
straight drive. For a turn in place, try `setWheelSpeeds(-0.15, 0.15)`
instead. What happens when the two paddles pull in opposite directions?

## What goes on the full-size robot?

Almost the same chain: decide how fast each wheel should go, predict
the voltage, measure the actual speed, and add a correction. You’ll
measure new dimensions and tune new gains, but you can bring those same
steps, and the same WPILib tools, with you.

The hardware difference is the last line. The XRP’s software layer
reports `12 V` because it can’t read the nominal `6 V` pack. In
[Lesson 07](../Lesson07C/) we worked around that by dividing by `6` and
clamping the resulting effort before calling `motor.set()`. Do that
**after adding** the feedforward volts and PID correction. A compatible
motor controller on a full-size robot can take the total directly with
`motor.setVoltage(volts)`.

Even perfect wheel-speed matching can’t tell you if one wheel slipped or
the robot got nudged. A future lesson could use the **gyro** (a sensor
that measures which way the robot has turned) to ask for a small turn
back toward the desired heading. That turn request could go through the
same wheel speed loop, just like the joystick does.

## Stage 2 (optional): Give the wall a vote

Remember how the [Lesson 08 bumper](../Lesson08C/) could back away from
cardboard even with your thumb off the stick? Let’s give this robot the
same reflex. Imagine another robot rolling toward your XRP while yours
is sitting still. The bumper can say **“slow down,” “stop,”** or
**“scoot back a bit.”** In Lesson 08 it asked for motor effort. Here it
asks for a speed, and the wheel controllers work out how many volts it
takes to move that fast.

### Where should the wall get a say?

In `drive()`, we still have one number that means “how fast the whole
robot should move forward or backward.” That’s what the bumper changes.
After turning the request into two wheel speeds, changing a single wheel
would also change the turn. And if we put the bumper in the joystick
command, autonomous would never see it.

```text
arcadeDrive() and DriveDistance → drive() → left and right wheel targets
                                     ↑
                       rangefinder can slow or reverse the request
```

In the [Stage 2 reference](stage2/), `tankDrive()` also goes through
`drive()`. A direct `setWheelSpeeds()` call still requests raw wheel
targets and skips the bumper. Use `drive()` when you want the bumper
included.

### Turn a fraction into a speed (even in reverse)

Reuse the Lesson 08 range settings: start at `0.40 m`, aim for `0.20 m`,
and use `0.04 m` of tolerance. Give the bumper its **own** `PIDController`
with `kP = 1 / (0.40 − 0.20) = 5`, and leave I and D off. The two wheel
controllers are working with encoder speeds; this one is listening to a
distance sensor.

Ask yourself: halfway from `0.40 m` to `0.20 m`, what should the bumper
allow? At `0.30 m`, the PID returns `−0.50`, just like Lesson 08.
Flip the sign and you get **half**. Here, half means half of
`MAX_SPEED_MPS`, so with the reference limit of `0.30 m/s`, the bumper
allows `0.15 m/s`. Multiply by the speed limit once to turn the fraction
into meters per second.

Now bring the cardboard to `0.15 m`. The error is `0.20 − 0.15 = +0.05 m`,
so the PID returns `+0.25`. Flip the sign and multiply by `0.30 m/s` to
get `−0.075 m/s`. With the stick centered, the driver is asking for `0.0`.
Which number wins? `min(0.0, -0.075)` gives `−0.075`, so both wheels get a
reverse target when there’s no turn request. The two wheel controllers
use feedforward and encoder feedback to follow it, just like a speed
you asked for with the stick.

In `subsystems/drivetrain.py`, call `_limitForwardSpeed()` at the beginning
of `drive()`, before computing the wheel targets. Here’s what that helper
does:

1. Check the distance even with the stick centered. Readings outside the
   warning zone or unusable values like `NaN` leave the request alone. A
   reading of exactly zero can be an input that hasn’t started sending
   data yet. Block forward motion, but wait for a positive reading before
   asking for automatic reverse.
2. For a positive reading inside the warning zone, calculate
   `limit = -self.bumper_pid.calculate(distance) * k.MAX_SPEED_MPS`.
   Then call `atSetpoint()`. Inside the tolerance band, set `limit = 0.0`.
   The automatic retreat only kicks in past the close edge of that band,
   about `0.16 m`.
3. Clamp the limit between `-VIRTUAL_BUMPER_MAX_REVERSE_MPS` and
   `MAX_SPEED_MPS`, then take the smaller of the limit and the driver’s
   request. The reference lets the bumper ask for at most `0.10 m/s` in
   reverse. You can still ask for faster reverse yourself.

In `commands/drivedistance.py`, change the autonomous request to
`self.drivetrain.drive(speed, 0.0)` so it goes through the same bumper.
What if autonomous is supposed to go a meter, but there’s a wall halfway
there? The bumper can slow it down or back it away, so the command might
never reach its distance. The reference gives it a timeout of about twice
the expected travel time plus one second, so it stops trying.

### Make a prediction, then try it

Run your version or go into [`stage2/`](stage2/) and run
`python -m robotpy sim --xrp`. Watch `drive/forward-limit` and both wheel
targets in the dashboard while driving straight:

| Distance or action | What you should see |
|---|---|
| Full forward at `0.40 m` | The bumper allows `0.30 m/s`, the reference’s full speed request. |
| Full forward at `0.30 m` | The bumper allows `0.15 m/s`. |
| Full forward at `0.23 m` | The target is zero because the robot is in the tolerance band. |
| Stick centered at `0.15 m` | Both wheels get a `−0.075 m/s` target. |
| Stick centered at `0.10 m` | The automatic reverse target is capped at `−0.10 m/s`. |
| Pull the stick back or ask for a turn | You can back away faster yourself. A turn request still works, even if the bumper is also asking for reverse. |

Try the cardboard test with room behind the XRP. Leave the stick centered,
bring the cardboard close enough for the XRP to back up, then hold the
cardboard still. Watch the wheel targets go negative, then return to zero
as the reading gets back inside the tolerance band. How far did the robot
actually roll before it stopped?

Without an XRP, run `python -m robotpy sim` and set analog input 2 to
`0.1875 V` to simulate a distance of `0.15 m`. Check the two wheel targets
and the voltage requests. The bumper picks the speed; the wheel controllers
figure out how to get there.
