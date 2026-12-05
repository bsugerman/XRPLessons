# Lesson 07: Who put that wall there?

In Lesson 01 we told the XRP to stop pushing when it got within 15 cm of
an obstacle. If you drove straight at a wall, you might still have heard
*smack*. Turning off the motors doesn’t erase the robot’s momentum. Think
of letting go of a shopping cart halfway down the aisle: it keeps rolling.

What if the XRP started easing off *before* it got that close? And what
if the wall came toward the robot instead? For this exercise, a piece of
cardboard can play the part of the wall. The fun part: if it gets too close,
the robot can scoot back all by itself.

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

In [Lesson 06](../Lesson06C/) we gave the motor a push based on what we
*expected* it to need. That was feedforward. Here we’re asking the sensor
what *actually happened*. WPILib’s `PIDController` gives us three ways to
respond to the error. The letters stand for **Proportional, Integral,
Derivative**. The names sound worse than the ideas.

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
the motor whine from Lesson 06? A tiny command might not get the wheels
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

Run the starter from `Lesson07C/` with your XRP connected:

```bash
python -m robotpy sim --xrp
```

Find `arcadeDrive()` in [`subsystems/drivetrain.py`](subsystems/drivetrain.py).
That’s where the starter checks for an obstacle closer than `0.15 m` and
cuts forward effort. Keep the joystick deadband there; replace the distance
check with the bumper below.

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

Then create the controller once, in `Drivetrain.__init__()`. We’ll reuse it
for each new reading:

```python
self.virtualBumper = PIDController(
    1.0 / (k.VIRTUAL_BUMPER_MAX - k.VIRTUAL_BUMPER_MIN),
    k.VIRTUAL_BUMPER_I,
    k.VIRTUAL_BUMPER_D,
)
self.virtualBumper.setSetpoint(k.VIRTUAL_BUMPER_MIN)
self.virtualBumper.setTolerance(k.VIRTUAL_BUMPER_TOL)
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

### 3. Put it in `arcadeDrive()`

After the joystick deadband, replace the starter’s obstacle check with:

```python
distance = self.getDistanceToObstacle()
if not math.isnan(distance) and distance < k.VIRTUAL_BUMPER_MAX:
    pidOutput = -self.virtualBumper.calculate(distance)

    if self.virtualBumper.atSetpoint():
        pidOutput = 0.0

    pidOutput = max(-1.0, min(1.0, pidOutput))
    fwd_speed = min(pidOutput, fwd_speed)
```

- `NaN` means “not a number.” The drivetrain uses it for an unusable reading,
  so skip those values.
- Call `calculate()` first; `atSetpoint()` checks the error from that
  calculation. At `0.23 m`, for example, you’re close enough, so use zero
  instead of creeping forward. At `0.18 m` you’re also close enough. Backing
  up starts only when the robot gets past the **near edge** of the band,
  about `0.16 m`.
- The last `min()` compares the bumper with the driver. If the bumper
  allows `0.50` and you only asked for `0.20`, you still get `0.20`. Turning
  goes through separately as before.

Try it first with the starter’s motor call. If a small forward or reverse
request just makes the motors whine, use the `apply_ks()` helper from
Lesson 06 Stage 1 on `fwd_speed` **after** the bumper has done its work.
This time you’re boosting one forward or reverse request, not both joystick
axes. The answer uses `kS = 0.5` as a starting value:

```python
self.drive.arcadeDrive(apply_ks(fwd_speed), -turn_speed, False)
```

With that boost, a little reverse request can become a fairly big motor
command. If your XRP scoots farther back than you expected, you just found
the difference between the number the bumper calculated and the effort
that reached the wheels.

## Try the cardboard test

Run your version or compare with the [finished answer](answers/). To run the
answer from `Lesson07C/`:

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

No XRP handy? Run `python -m robotpy sim` and use analog input 2 in the
simulator to change the rangefinder reading (`0.375 V` represents `0.30 m`).
You can check the output directions in simulation. The actual robot shows
you how far it coasts and what static friction feels like.

Here the sensor tells us how far away the wall is. In
[Lesson 08](../Lesson08C/), the sensors will tell us how fast the **wheels**
are turning. We’ll use Lesson 06’s prediction to get close, then use
feedback to fix the part we guessed wrong.
