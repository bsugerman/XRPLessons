# Lesson 05M: Get there without sailing past it

Put a strip of tape on the floor and walk toward it. Now try to land your
toes on the tape **without shortening your steps**. You’ll probably land
just short or stomp right over it. In Lesson 04 our XRP did something
similar: it used the same motor effort right up to the goal, then we told
it to stop. The wheels didn’t get the memo instantly.

This time we’ll teach the robot to hurry when it’s far away and ease off
as it gets close. Then we’ll time it around a square. If the robot takes
a scenic detour, the stopwatch is going to notice.

This is the MagicBot version of Gene Panov’s video at
https://www.youtube.com/watch?v=ckXZJz5kH6A. Please watch it, then the
text below will help you out.  This project starts from the [finished
Lesson04M robot](../Lesson04M/answers/) and lets you try the same idea
in MagicBot. As before, finished code is available in the `answers/`
directory in case you get stuck.

In the video, Dr. Panov calls the gamepad `j0`, short for “joystick
zero.” Here it’s called `self.gamepad` and still uses Driver Station port 0.

## Run the starter and make a prediction

From `Lesson05M/`, run:

```bash
python -m pip install -r requirements.txt
python -m robotpy sim --xrp
```

Without a connected XRP, use `python -m robotpy sim`. Use an Xbox
controller on Driver Station port 0. The starter keeps the fixed-effort
buttons from Lesson 04M, so you can try those first. The proportional
waypoint race is already selectable in Autonomous.

| What you press | Starter | [Finished answer](answers/) |
|---|---|---|
| Y | Drive another 10 in. | Drive to the field point `(20, 0)`, 20 in ahead of the origin. |
| Right bumper | Turn 45° right from the current heading. | Aim at an absolute heading of −45°. |
| Left bumper | Turn 45° left from the current heading. | Aim at an absolute heading of +45°. |
| D-pad up | Cancel the active drive action and make this spot and heading the new origin. | Same. |

The other controls still work: use the left stick to drive, A to back up
10 in, X to raise and lower the arm, B to set the arm halfway up, D-pad
down for the measured full square, and D-pad right for the half square.

`driveDistance(speed=-0.7, inches=10)` backs up 10 inches from wherever
you press A. It measures from the position where that move started.
`goToPoint(20, 0)` sends the robot to the same field point each time,
even if you start somewhere else.

## 1. Start with “How far off am I?”

Imagine lining your bike up with a chalk arrow. If you’re pointing across
the driveway, you need a big turn. If you’re nearly lined up, a nudge will
do. Let’s turn that into a rule the XRP can follow:

```text
how hard to turn = how far off we are × kP
```

The difference between the goal and the measurement is the **error**.
`kP` is the **proportional gain**: it tells the robot how much effort to
use for a given error. Double the error and the calculation asks for
twice the effort, until it hits a limit. These efforts are fractions of
what the motors can take, not meters per second or volts.

**In the Commands version**, an `AimToDirection` command took an
angle, and the scheduler ran its `execute()` and `isFinished()` methods.
**Here**, `aimToDirection()` starts the `aim_to_direction` state in
[`components/drive_actions.py`](components/drive_actions.py). MagicBot
calls that state again every loop, so we can keep reading the gyro and
adjusting the turn.

In the state, the heading error comes from two `Rotation2d` objects:

```python
error = (self.targetHeading - self.drivetrain.getHeading()).radians()
```

That subtraction takes the short way around. If you’re facing `179°` and
want to face `−179°`, the error is `+2°`. Nobody needs to spin the robot
around 358° for a two-degree mistake.

WPILib headings count counterclockwise as positive, so `+45°` is left of
the starting direction. Our drivetrain’s `arcadeDrive()` asks for a right
turn with a positive turn input. `_turnEffort()` flips the sign before it
hands the number to the drivetrain. That’s why the answer uses
`self.driveActions.aimToDirection(-45)` for the **right** bumper, even
though the old `rotateAngle(45, ...)` turned right with a positive number.

### Try changing the gain

Look for `TURN_KP` near the top of `components/drive_actions.py`. The
starter uses the equivalent of `0.002` effort per degree; the answer uses
`0.01`. The code divides by `math.radians(1.0)` because the controller
calculates its error in radians. For the answer gain, a `30°` error asks
for `0.30` turn effort before limits.

There are three details to watch on the robot:

- **Too much:** We cap the effort at the limit requested by the action.
  If the calculation asks for `1.4` on a motor that tops out at `1.0`,
  wishing harder won’t help.
- **Too little:** When turning in place, the state asks for at least
  `0.15` effort while it’s still outside the tolerance. The
  [drivetrain](components/drivetrain.py) also keeps the Commands
  version’s trick of pulsing the motors for very small requests. Watch how
  neatly your own XRP moves near the goal; your robot may need different
  numbers. We’ll take a closer look at getting the wheels moving in
  [Lesson 07](../Lesson07C/).
- **Close enough:** Within `3°`, the state stops asking for a turn. It
  waits until the gyro also says the robot is turning slowly enough
  (`50°/s` or less) before calling `done()`. If the turn doesn’t settle in
  five seconds, it gives up.

Change the bumper calls in [`robot.py`](robot.py) to
`aimToDirection(-45)` and `aimToDirection(45)`. Reset with D-pad up, then
press the right bumper twice. The second press should aim for the **same
heading**, not turn another 45°. Try two values of `TURN_KP` and compare.
Does a bigger gain help the robot get there, or does it make it swing
past the target and come back?

## 2. Drive to a spot, not just a distance

**In the Commands version**, `GoToPoint` used the drivetrain’s pose in a
command to steer toward a field coordinate. **Here**, `goToPoint()` starts
the `drive_to_point` state in the same `DriveActions` component. The
drivetrain still owns the sensors and motors; the action reads its
estimated position (called its **pose**) and asks for forward and turn
effort.

Stand behind the robot where you reset it. Picture a grid on the floor:
positive `x` is ahead, positive `y` is to your left, and `(0, 0)` is the
origin. The coordinates are in **inches**. The point `(20, 0)` stays
in the same spot on that grid even if you steer the robot somewhere else.

Every loop, the state draws a new arrow from the robot to the target:

```python
pose = self.drivetrain.getPose()
toTarget = self.targetPosition - pose.translation()
distance = toTarget.norm()
```

The arrow’s length tells us how far to go. Its angle tells us which way
to face. If the target is more than `45°` away from where we’re pointing,
the robot turns in place first. Otherwise it drives and steers at the
same time. It adds a little extra steering when it drifts away from the
original line to the target; that extra correction is capped at `20°`.

When `slowDownAtFinish` is on, forward effort also uses P:

```text
forward effort before limits = inches left to travel × TRANSLATE_KP
```

At 10 inches away, `TRANSLATE_KP = 0.04` asks for `0.40` effort; at
4 inches it asks for `0.16`. The code keeps a minimum of `0.30`
effort until we’re within about one inch. Inside that little circle
around the target, we call it a success and stop asking for motion.
If we’re still outside the circle after five seconds, the action ends
without reporting success.

Change the Y branch to `self.driveActions.goToPoint(20.0, 0.0)`.
Press D-pad up and try it. Next, move the robot a little to one side
without resetting. Where do you think Y will take it now? Look at
`x`, `y`, and `distance-to-target` (inches), and `z-heading-target` (degrees)
in the dashboard.
Is the robot heading back toward the same piece of tape?

## 3. Time a square made of four points

**In the Commands version**, autonomous used `.andThen()` to chain
`GoToPoint` commands and start and stop the stopwatch. **Here**,
[`autonomous/waypoint_race.py`](autonomous/waypoint_race.py) uses an
`AutonomousStateMachine`. It resets the map, starts the stopwatch, and
sends one point at a time to the same `DriveActions` component you used
from Y.

| Stop | `x` (in) | `y` (in) |
|---|---:|---:|
| First corner | `25` | `0` |
| Second corner | `25` | `25` |
| Third corner | `0` | `25` |
| Back to the start | `0` | `0` |

That’s a 25-inch square. Instead of writing out four nearly identical
states, the race uses `waypointIndex` to remember which point it’s on.
When a point is reached, it adds one and runs the same state again
with the next pair of numbers. If an action times out, the race stops
instead of crossing off a point it never reached.

**In the Commands version**, a `Stopwatch` subsystem reported the time
in `periodic()`. **Here**, the [`Stopwatch` component](components/stopwatch.py)
reports `race-time` in `execute()` and leaves the last time on the screen
when it stops. Check `race-finished` too: a low time doesn’t count as
a record if the robot only made it around one corner.

Select **Waypoint Race** (the default) in the autonomous chooser. The
starter requests reduced effort near the last point only. The answer
lets the robot ease off near every point. Try both after tuning the
turn gain so both versions can complete the route. Does slowing down at
every corner make the race faster or slower on your floor? Did it help
you end up closer to the starting mark?

## Compare with the answer

From `Lesson05M/`, run:

```bash
cd answers
python -m robotpy sim --xrp
```

To try the numbers without an XRP, set **analog input 2** to `0.50 V` in
the simulator so the rangefinder reports `0.40 m` and the bumper allows
forward motion. The simulated encoders and gyro don’t move by themselves
in this project. Change the gyro’s `angle_z` in degrees to test a turn.
To test a straight approach or a waypoint, advance both encoder counts in
the direction the wheels would turn and watch the distance and heading
targets. A connected XRP lets you see the real tradeoffs: how much it
coasts, when the motors struggle, and whether the whole route is repeatable.
