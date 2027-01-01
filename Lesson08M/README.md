# Lesson 08M: Who put that wall there?

In Lesson 01 we told the XRP to stop pushing when it got within 15 cm of
an obstacle. If you drove straight at a wall, you might still have heard
*smack*. Turning off the motors doesn’t erase the robot’s momentum. Think
of letting go of a shopping cart halfway down the aisle: it keeps rolling.

What if the XRP started easing off *before* it got that close? And what
if the wall came toward the robot instead? For this exercise, a piece of
cardboard can play the part of the wall. The fun part: if it gets too close,
the robot can scoot back all by itself.

This is the MagicBot twin of [Lesson 08C](../Lesson08C/). We’ll keep the
joystick and arm from [Lesson 07M](../Lesson07M/) and put the new bumper
in the drivetrain component.

## Feedback: look, compare, do it again

Try walking toward a line on the floor and stopping with your toes on it.
You’re probably taking shorter steps near the line. If you step past it,
you can see that and step back. You didn’t have to plan every step before
you started: you kept looking and adjusting. That’s **feedback**.

Our XRP can do something similar with its front distance sensor:

1. Pick a distance to aim for. That’s the **setpoint**.
2. Read the sensor. That’s the **measurement**.
3. Subtract the measurement from the setpoint. That’s the **error**: how
   far off we are, with a sign that tells us which side we’re on.
4. Use the error to decide how much motor effort to ask for, then do it
   again with the next reading.

In [Lesson 07M](../Lesson07M/) we gave the motor a push based on what
we *expected* it to need. That was feedforward. Here we’re asking the
sensor what *actually happened*. WPILib’s `PIDController` gives us
three ways to respond to the error. The letters stand for
**Proportional, Integral, Derivative**. The names sound worse than the
ideas. We’ll start by describing what the robot does. If you want to see
all three terms with numbers, there’s an [extra walkthrough](#pid-with-numbers)
at the end.

### P: How far off am I right now?

Try standing two steps from the line. You’d take a bigger step than if you
were two centimeters away. P works like that: multiply the current error
by a number called `kP`. A bigger `kP` makes the same error ask for a bigger
change. This number is called a **gain**.

Bigger isn’t always better. Imagine the robot driving too hard toward the
line, overshooting, and then backing up too hard. Now it’s on the wrong
side again. That back-and-forth is called **oscillation**:

![The distance swings back and forth across the target line](images/Ex01.png)

### D: How fast is the error changing?

Imagine two robots 10 cm from the line. One is barely rolling; the other
is zipping toward it. Same error, very different chances of overshooting.
D looks at how fast the error is changing. If it’s shrinking quickly,
D can pull back on what P is asking for. That can help the robot settle
instead of playing ping-pong with the target.

We can also decide that “close enough” counts. That’s a **tolerance**.
The gray stripe in the next picture is the range we’d accept. The robot
slows more smoothly here but stalls just outside that stripe. Remember
the motor whine from Lesson 07? A tiny command might not get the wheels
moving at all.

![The distance levels off just above the gray band around the target](images/Ex02.png)

### I: How long have I been off?

If the robot is stuck just short of the target, P keeps giving it the same
tiny push. I adds up the error over time. As long as the error keeps pointing
the same way, the extra push can build until the robot moves.

![The distance levels off, then drops into the gray band](images/Ex03.png)

There’s a catch: a robot that’s been stuck for a while can build up more
push than it needs. When it finally moves, it may go too far. That’s called
**integral windup**. We’ll keep both `kI` and `kD` at zero in this exercise,
so you can look at a distance reading and predict what P will do on its own.

## Build the virtual bumper

Run the starter from `Lesson08M/` with your XRP connected:

```bash
python -m pip install -r requirements.txt
python -m robotpy sim --xrp
```

**In the Commands version**, the default `ArcadeDrive` command reads the
stick and calls `arcadeDrive()`, where the drivetrain checks the sensor and
writes to the motors. **Here**, `teleopPeriodic()` in [`robot.py`](robot.py)
reads the stick and handles the deadband. The drivetrain’s `arcadeDrive()`
only remembers the request. `execute()` reads that request and the sensor
before it writes to the motors.

`getAverageDistanceInch()` measures how far the wheels have traveled, and
dashboard `x` and `y` are also in inches. The rangefinder measures the gap
in front of the robot. `getDistanceToObstacle()`, the dashboard’s `distance`
reading, and the bumper’s PID settings all use meters.

Find `execute()` in [`components/drivetrain.py`](components/drivetrain.py).
That’s where the starter blocks forward effort at `0.15 m`. When we replace
that check, we’ll let it look at the distance even when the stick is centered.
After all, the **cardboard** might be moving.

### 1. Pick three distances

Put these in `constants.py` and add `import constants as k` to the
drivetrain file, as the answer does:

```python
VIRTUAL_BUMPER_MAX = 0.40  # Start paying attention at 40 cm.
VIRTUAL_BUMPER_MIN = 0.20  # Aim to leave 20 cm of space.
VIRTUAL_BUMPER_TOL = 0.04  # Within about 4 cm either way is close enough.
VIRTUAL_BUMPER_I = 0.0
VIRTUAL_BUMPER_D = 0.0
```

At the outer edge (`0.40 m`), we want the driver to have the whole range of
effort available. At the goal (`0.20 m`), the bumper’s output should be zero.
That’s a change of `1.0` in effort over `0.20 m`, so `kP = 1.0 / 0.20 = 5`.
Put the import at the top of the drivetrain file:

```python
from wpimath.controller import PIDController
```

**In the Commands version**, the drivetrain creates the controller in
`__init__()`. **Here**, create it once in the component’s `setup()`, where
MagicBot runs its one-time configuration. `execute()` will reuse the
same controller for each new reading:

```python
self.bumper_pid = PIDController(
    1.0 / (k.VIRTUAL_BUMPER_MAX - k.VIRTUAL_BUMPER_MIN),
    k.VIRTUAL_BUMPER_I,
    k.VIRTUAL_BUMPER_D,
)
self.bumper_pid.setSetpoint(k.VIRTUAL_BUMPER_MIN)
self.bumper_pid.setTolerance(k.VIRTUAL_BUMPER_TOL)
```

### 2. Follow the minus sign

Suppose the rangefinder reads `0.30 m`. WPILib subtracts the reading from
the goal: `0.20 − 0.30 = −0.10 m`. Multiply by `5` and the controller returns
`−0.50`. We still have room to go **forward**, so flip the sign: the driver
can ask for up to `+0.50` before the bumper steps in.

Now suppose a piece of cardboard is held just `0.15 m` away. This time the
error is `+0.05 m`. Flip the sign of the controller’s `+0.25` output and
you get `−0.25`. That means **reverse**. Even with the stick centered, the
smaller of `0.0` and `−0.25` is `−0.25`. You didn’t need to write a separate
“run away!” command. The sign did the work.

### 3. Check the wall in `execute()`

In `execute()`, replace the starter’s obstacle check with the code below.
Keep these lines before the motor call. Start with `self.forward`, the
effort the driver asked for this loop:

```python
fwd = self.forward
distance = self.getDistanceToObstacle()
if distance == 0.0:
    fwd = min(fwd, 0.0)
elif 0.0 < distance < k.VIRTUAL_BUMPER_MAX:
    limit = -self.bumper_pid.calculate(distance)

    if self.bumper_pid.atSetpoint():
        limit = 0.0

    limit = max(-1.0, min(1.0, limit))
    fwd = min(fwd, limit)
```

- `NaN` means “not a number.” An unusable reading fails the range check.
  Exactly zero can mean the rangefinder hasn’t started sending data, so
  block forward effort but wait for a positive reading before reversing.
- Call `calculate()` first; `atSetpoint()` checks the error from that
  calculation. At `0.23 m`, for example, you’re close enough, so use zero
  instead of creeping forward. At `0.18 m` you’re also close enough. Backing
  up starts only when the robot gets past the **near edge** of the band,
  about `0.16 m`.
- The last `min()` compares the bumper with the driver. If the bumper
  allows `0.50` and you only asked for `0.20`, you still get `0.20`. A
  negative limit can win against a centered stick. Turning goes through
  separately as before.

Try it first with the starter’s motor call. If a small forward or reverse
request just makes the motors whine, copy `apply_ks()` from
[Lesson 07M Stage 1](../Lesson07M/stage1/robot.py) into the drivetrain file.
Set its default to `k.DRIVE_kS` and put `DRIVE_kS = 0.5` in `constants.py`.
That’s a fraction of motor effort, not volts. This time, use the helper
**after** the bumper has worked out `fwd`: we’re boosting one forward or
reverse request, not both joystick axes.

```python
self.drive.arcadeDrive(apply_ks(fwd), -self.rotation, False)
```

At `0.15 m`, the bumper asks for `−0.25` with the stick centered.
`apply_ks()` turns that into `−0.625` before the arcade mix. If your XRP
scoots farther back than you expected, you just found the difference
between the number the bumper calculated and the effort that reached the
wheels. Once the reading is back inside the tolerance band, the bumper
returns zero, and `apply_ks(0.0)` stays zero.

MagicBot clears the joystick request at the end of every loop. `execute()`
still runs on enabled loops, so an obstacle can make the robot back up
without a new request from the joystick. When the robot is disabled,
`execute()` stops running and `on_disable()` stops the motors directly.

## Try the cardboard test

Run your version or compare with the [finished answer](answers/). To run the
answer from `Lesson08M/`:

```bash
cd answers
python -m robotpy sim --xrp
```

Look at `distance` on the dashboard as you try these:

| Try this | What do you expect? |
|---|---|
| Drive straight toward the cardboard from beyond `0.40 m`. | The bumper starts cutting the forward request as you get closer. |
| Ask for forward at `0.23 m`. | The reading is in the tolerance band. The forward request goes to zero. |
| Leave the joystick centered and move the cardboard to about `0.15 m`. | The XRP can back away on its own. Hold the cardboard still and see where it settles. |

No XRP handy? Run `python -m robotpy sim`. It’s expected that MagicBot
doesn’t load an autonomous mode for this exercise. Use analog input 2 in
the simulator to change the rangefinder reading: `0.375 V` represents
`0.30 m`, and `0.1875 V` represents `0.15 m`. Check the motor outputs as
the distance changes. The actual robot shows you how far it coasts and
what static friction feels like.

Here the sensor tells us how far away the wall is. In
[Lesson 09](../Lesson09C/), the sensors will tell us how fast the **wheels**
are turning. We’ll use Lesson 07’s prediction to get close, then use
feedback to fix the part we guessed wrong.

---

## PID with numbers

Take another look at the graphs above. Imagine a robot trying to hold
`0.20 m` from the wall with just P, using a made-up gain of `3`. Here’s
what the numbers could look like before any tolerance or static-friction
boost. This example isolates the PID math, so it skips the bumper’s
warning zone and joystick check.

| Rangefinder reading | Error (`goal − reading`) | P output (`3 × error`) | After we flip the sign |
|---:|---:|---:|---|
| `0.50 m` | `−0.30 m` | `−0.90` | `+0.90`: a big push forward |
| `0.30 m` | `−0.10 m` | `−0.30` | `+0.30`: a smaller push forward |
| `0.10 m` | `+0.10 m` | `+0.30` | `−0.30`: oops, back up |
| `0.25 m` | `−0.05 m` | `−0.15` | `+0.15`: try going forward again |

What would D see? Say the reading drops from `0.30 m` to `0.28 m` in
`0.02 s`. The error goes from `−0.10 m` to `−0.08 m`, a change of `+0.02 m`
at a rate of `+1 m/s`. With a made-up `kD = 0.05`, D adds `+0.05` to the
raw output. P says `−0.24`, so P and D together say `−0.19`. After the sign
flip, we ask for `+0.19` effort instead of `+0.24`. That’s how D can ease
off when the wall is getting closer quickly.

I is more like a frustration timer. Say the robot gets stuck at `0.23 m`
for half a second with a tighter tolerance than we used in the lesson.
The error holds at `−0.03 m`. In half a second the accumulated error
changes by `−0.03 × 0.5 = −0.015 m·s`. With a made-up `kI = 2`, that would
add `−0.03` to the raw output, or `+0.03` more effort after the flip.
It can build until the motor moves, but it can also keep pushing after
the robot has moved far enough. That’s why our example keeps I off and uses
the small push from Lesson 07M when static friction gets in the way.
