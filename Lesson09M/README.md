# Lesson 09M: Why won’t this thing drive straight?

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

This is the MagicBot twin of [Lesson 09C](../Lesson09C/). We’ll reuse the
motor model from [Lesson 07M](../Lesson07M/) and the feedback idea from
[Lesson 08M](../Lesson08M/), but the sensor we listen to first is the wheel
encoder.

## First, catch it in the act

From `Lesson09M/`, install the packages if needed, then run the starter
on a connected XRP:

```bash
python -m pip install -r requirements.txt
python -m robotpy sim --xrp
```

On the dashboard, look at `drive/left-setpoint` and `drive/right-setpoint`:
those are the speeds we’re asking for. Then look at `drive/left-measured`
and `drive/right-measured`: those are the speeds the **encoders** report.
An encoder counts little steps as each wheel turns. Try driving straight.
Can you get the same two targets and different measured speeds?

The starter turns a speed request into an effort and calls `motor.set()`
in the drivetrain’s `execute()`. That tells the motor how hard to try.
The code reads the encoders for the dashboard but never uses those
readings to change the effort. That’s called **open loop**. To check the
calculations without an XRP, run
`python -m robotpy sim`; the starter doesn’t simulate how fast a real wheel
will spin on your floor.

## Stage 1: Make each wheel keep up

### Who does what: feedforward and PID

Suppose we want both wheels to roll at `0.15 m/s`, or about 15 cm in one
second. The [Lesson 07M](../Lesson07M/) motor model might guess that each
wheel needs `4.65 V`. Give them that voltage right away. That’s
**feedforward**: a good guess based on the speed we asked for.

Now suppose the left wheel is moving at `0.10 m/s` and the right wheel is
already at `0.15 m/s`. Which needs more voltage? Only the left. In
[Lesson 08M](../Lesson08M/) we used distance to work out how far we were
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

**In the Commands version**, a default `ArcadeDrive` command reads the
stick and a scheduled `DriveDistance` command handles autonomous.
**Here**, `teleopPeriodic()` reads the stick, and an autonomous state
handles the one-meter drive. Both leave requests for the drivetrain
component; neither needs to decide what voltage goes to a motor.

```text
teleopPeriodic() → arcadeDrive() → drive() → left and right speeds
                                                      ↓
DriveDistance (autonomous state) ─────────→ setWheelSpeeds()
                                                      ↓
                          execute() runs feedforward + PID for each wheel
                                                      ↓
                                     turn volts into XRP motor effort
```

Once the targets are set, the wheel controllers don’t need to know who
asked. The [`DriveDistance` state](autonomous/drive_distance.py) uses its
own PID to decide *how fast to go* based on how much distance is left.
The wheel controllers decide *how many volts to send*. Think of the
distance controller as someone saying “walk a little slower, we’re almost
there,” not someone grabbing your shoes. Try **Drive One Meter** in the
autonomous chooser when you’re ready to compare it with the joystick.

The first time the state runs, `initial_call` is true, so it saves the
starting encoder distance. On later loops it uses the distance traveled
since that reading. When the distance PID says it’s close enough, the
state clears the wheel targets and calls `done()`.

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

Open [`components/drivetrain.py`](components/drivetrain.py).
**In the Commands version**, the drivetrain creates its own hardware
and controllers in `__init__()`. **Here**, `createObjects()` in `robot.py`
creates the hardware, and MagicBot hands it to the drivetrain component.
The `TODO` in `setup()` is where we configure the controllers once the
hardware is available. In `constants.py`, start with these example
gains. We’ll check them on the robot later:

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
at the top, then add this in `setup()`:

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

**In the Commands version**, `periodic()` runs the wheel controller, even
when the robot is disabled. **Here**, MagicBot calls the drivetrain’s
`execute()` every enabled loop, about every 20 milliseconds. Both joystick
and autonomous requests are ready by then. The starter already reads both
encoders there. Replace the two open-loop motor writes with this:

```python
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
```

Keep the dashboard updates and the code that tracks where the robot is from
its sensors (called **odometry**). See the reference for the
`drive/left-voltage` and `drive/right-voltage` dashboard lines. They show
what the controllers ask for *before* clamping, which will be handy in a
minute.

The starter’s `setWheelSpeeds()` already only stores targets. MagicBot’s
`will_reset_to(0.0)` clears them after every loop. Think of the targets
as a sticky note the joystick or autonomous writes for this loop. If
nobody writes a new note next time, the targets are zero. Feedforward
then asks for zero volts, but when enabled, PID can still tell a moving
wheel to slow down.

In `stop()`, reset both PID controllers after setting the targets to
zero, so they don’t remember an old error. Keep the immediate zero motor
writes in `on_disable()`: MagicBot doesn’t call `execute()` while
disabled, so that hook is where the motors are stopped directly.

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
`setup()`. *Kinematics* here just means the math that turns a request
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

`arcadeDrive()` already applies the joystick deadband and scales the
values into these units. You don’t need to apply another deadband in
`teleopPeriodic()`.
It flips the sign on rotation because pushing the stick right asks for
a right turn, while WPILib’s positive turn is left. The other drive
option, `tankDrive()`, lets you ask for one speed per side.

## Try the finished version, then tune yours

Try running your code. If it burps, compare your work with the
[Stage 1 reference](stage1/). To run it from `Lesson09M/`:

```bash
cd stage1
python -m robotpy sim --xrp
```

Now it’s time to tune.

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
rolling, like you did in Lesson 07M. Use the starter and drive straight.
Divide the dashboard’s wheel target by `MAX_SPEED_MPS` to find the effort
the starter sends to the motor. With the reference limit, a target of
`0.12 m/s` means `0.12 / 0.30 = 0.40` effort. That’s about
`0.40 × 6 V = 2.4 V` for `kS`. The stick position itself isn’t the effort;
it goes through a deadband and gets squared. For `kV`, try two different
steady speeds in the same direction and record the effort (converted to
volts) at each. Divide the change in volts by the change in speed. That
tells you how many more volts it took for each extra meter per second.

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
[Lesson 07M](../Lesson07M/) we worked around that by dividing by `6` and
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

Remember how the [Lesson 08M bumper](../Lesson08M/) could back away from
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

In `components/drivetrain.py`, create the bumper’s PID in `setup()` and
call `_limitForwardSpeed()` at the beginning of `drive()`, before
computing the wheel targets. Here’s what that helper does:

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

**In the Commands version**, you changed the request inside the
`DriveDistance` command and used a `Timer` to end it. **Here**, change the
request in `autonomous/drive_distance.py` to
`self.drivetrain.drive(speed, 0.0)` so the MagicBot state goes through the
same bumper. The state already gets `state_tm`: how long it’s been
running. If the wall keeps the robot from reaching its goal, the state
stops trying after about twice the expected travel time plus one second.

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
