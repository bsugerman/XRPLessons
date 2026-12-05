# This drive sucks!!

If you only push a little on the joystick, the motors make a high-pitch
whine and they don't do anything. You have to push a decent amount on the
controller before they do anything, and then they leap into action. It's
especially bad for turning. What can be done?

The whining is because the motors are using pulse-width modulation
(PWM) and you are literally hearing the pulses resonate through the
motors.  In a very general sense, you should be able to change this
frequency to be outside the range of human hearing. Unfortunately, the
actual PWM signal sent to the onboard H-bridge motor
drivers (DRV8411A on V1 boards) is generated
directly by the XRP's onboard microcontroller firmware and not by the
WPILib software or another user-controlled system. So, either you
download, modify, and flash the `xrp-wpilib-firmware` in C++ onto the
Raspberry Pi, or you deal with the noise.

But let's go back to **why** this noise is happening. The motor isn't
able to overcome all its internal sources of friction (static friction)
and so you are hearing the pulses shudder through the motor, plastic housing,
robot, etc. Why not just adjust everything so that the smallest
speed the motor is allowed to turn is just above this level of static
friction?

Guess what? That is what Feedforward motor controls do. If you've
ever heard someone talk about "PID Tuning" and they mention setting
the "S, V, and A" constants, they are doing feed-forward motor
control. The "S" term (sometimes written `kS` in WPILib code) is the
amount of oomph (power, voltage, current, whatever) that is needed to
overcome static friction. I'll explain PID in Lesson 07.

## More about FeedForward 

Feed Forward also includes a `kV` term for velocity and `kA` term for
acceleration, in addition to the `kS` term for static friction. In our
example above, if we needed 11% power just to make the motor start to turn,
we would set `kS=0.11`. Once we reach the setpoint, we cut all power to
0% so kS stops pushing.

`kV` and `kA` are only used when there is a moving target, meaning
we aren't saying "get to 0.2-m distance eventually," but we are
following a smooth speed schedule that dictates how fast you
should be moving at every millisecond. These are called "Motion Profiles"
and a common one is the Trapezoidal Profile, which has a ramp up
to a constant speed, a duration at that speed, then a ramp down to
stopping. 

* `kV` is velocity feedforward: the power to keep cruising at steady
 speed.  Imagine you want the robot to drive at a steady 1 meter per
 second. Because of air resistance, gear drag, and motor back-EMF
 (electricity the spinning motor generates against your battery), it
 might take a constant 40% power just to maintain 1 m/s. If you only
 used kP, the robot would have to fall behind its schedule to create
 enough error to generate that 40% power. kV supplies that 40% upfront
 so kP stays near zero.

* `kA` is acceleration feedforward: the extra burst of power needed to
 change speed. Pushing a heavy robot from 0 m/s up to 1 m/s takes way
 more muscle than keeping it rolling once it's already moving (just
 like pushing a heavy shopping cart). When your motion profile says
 "accelerate right now," kA gives an instant kick of extra power so the
 heavy robot doesn't lag behind at the start-and gives a reverse kick
 when it's time to brake.

## When do I need what?

* Simple point-to-point movement: `kS` overcomes static friction, and `kP`
gets you from Point A to B. You might need `kD` for braking.

* Smoothly-controlled speed or autonomous path: `kS`, `kV`, `kA` are
going to do 90% of the work, and `kP` will clean up little bumps or
wiggles, like literal bumps in the road or a battery lag.

# Using feedforward with our XRP robot

WPILib includes built-in support for PID and feedforward controlling.
Unfortunately, they give output in Volts and our XRP robot needs drive
values in percentages from -1 to 1. So using WPILib's
`SimpleMotorFeedforward` class would require a little swindle by dividing
all its output by 12 (assuming it thinks it is sending 12 V to a motor). We'll
try that out in a later stage of this lesson, but first, let's try some
cheap-and-dirty methods.

## The starting code

This folder is the command-based version of the robot from Lesson 02. The
starting project is complete and runnable:

```text
Lesson06C/
├── robot.py
├── robotcontainer.py
├── commands/
│   ├── arcadedrive.py
│   └── movearm.py
└── subsystems/
    ├── arm.py
    └── drivetrain.py
```

It already has the joystick deadband, the simple obstacle stop, and the arm
button. Run it once so you can feel the problem:

```bash
python -m robotpy sim --xrp
```

Push the stick a little. The motors whine and the robot does not move until
the stick is well past the deadband.

## Adding feedforward `kS` manually

In the command-based version of the robot, `robot.py` does not read the
joystick. The drivetrain's default command does that in
`commands/arcadedrive.py`:

```python
    def execute(self) -> None:
        fwd = wpimath.applyDeadband(self.forward(), DEADBAND)
        rot = wpimath.applyDeadband(self.rotation(), DEADBAND)
        self.drive.arcadeDrive(fwd, rot)
```

`self.forward()` and `self.rotation()` are the lambdas that
`robotcontainer.py` passes in. They read the joystick only when the
scheduler calls `execute()`, once per loop. That makes `execute()` the place
where the controller values enter the drivetrain, so it is also the place to
add feedforward.

If we want to implement a feedforward static friction term, we just need to
make sure that the two speeds `fwd` and `rot` are never less than some `kS`
value that we have to determine by experimentation. Right now the speed value
runs from 0.0 to 1.0. We need to remap that to run from `kS` to 1.0, except if
speed==0.0, in which case we leave it alone. We also need to make sure that
if speed is negative, it stays that way. There are lots of ways to compute
this. Here is just one:

```python
def apply_ks(speed: float, ks: float = kS) -> float:
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)
```

Put this function at the top of `commands/arcadedrive.py`, next to the
`DEADBAND` constant, and add `import math`. The reference uses `kS = 0.5`
for the XRP; tune that on your own robot.

What does this do? It starts with value `kS` as the minimum, then adds
your speed request, which was from `0 - 1`, scaled to `kS - 1`. The
`math.copysign` is a convenient way of saying "if my speed was negative,
make sure what you return is negative too."

Now when we read a speed from the controller, after applying deadband,
we can also apply feedforward correction. Or we can be really clever and
do both deadband and feedforward in the same function. **However, this
causes something disastrous.** Let say we want to go straight forward, but
the controller is just a tiny bit to the left. So the `fwd_speed=0.90`
and the `turn_speed=0.1`. Because kS was applied to each drive speed
separately, the motors receive `fwd_speed=0.90` and `turn_speed=kS`. Now
we are turning wildly even though we wanted to go straight.

What this raises is that **tiny changes in the drive code can have huge
impacts on how the robot behaves**, which explains why so much time and
care has to be spent at the beginning of any programming season with
"tuning" the drives, i.e. making sure they act the way they should for
autonomous driving, and the way that works for humans during
teleoperated driving.

One solution is to treat the `fwd` and `turn` speeds as the y and x
components of a vector, and apply deadband/kS to the length of that vector.
Here is a version of that code, which also belongs in
`commands/arcadedrive.py`:

```python
def feedforward(fwd: float,
                turn: float,
                ks: float = kS,
                deadband: float = DEADBAND) -> tuple[float, float]:
    """Apply deadband and kS feedforward to the magnitude of the request."""
    # First measure the length of the speed request
    magnitude = math.hypot(fwd, turn)

    # now apply simple deadband
    if magnitude <= deadband:
        return 0.0, 0.0

    # Rescale magnitude smoothly from [deadband, 1.0] -> [0.0, 1.0]
    norm_mag = min((magnitude - deadband) / (1.0 - deadband), 1.0)

    # Apply kS to the overall magnitude, not individual axes
    scaled_mag = ks + (1.0 - ks) * norm_mag

    # Project back onto fwd and turn using the original angle
    scale_factor = scaled_mag / magnitude
    return fwd * scale_factor, turn * scale_factor
```

Then use it in `ArcadeDrive.execute()` instead of the two separate deadband
calls:

```python
    def execute(self) -> None:
        fwd, rot = feedforward(self.forward(), self.rotation())
        self.drive.arcadeDrive(fwd, rot)
```

`feedforward()` already applies the deadband, so do not call
`wpimath.applyDeadband()` a second time.

## Where each piece lives

| Piece | File | Why it lives there |
|---|---|---|
| Joystick lambdas | `robotcontainer.py` | Wiring: which controller axis feeds which command input |
| `DEADBAND`, `kS` | `commands/arcadedrive.py` | Values used only by the driving command |
| `apply_ks()`, `feedforward()` | `commands/arcadedrive.py` | Input shaping for the driver's speed request |
| `arcadeDrive()` | `subsystems/drivetrain.py` | Only the subsystem touches the motors |

The drivetrain subsystem does not know about `kS`. It receives a drive
request in `[-1, 1]` and sends it to the motors. Feedforward is about
turning a human's joystick request into a useful motor request, so it stays
in the command.

When you implement all of this, you might notice that your robot is
turning even when you ask it to go straight forward. That is because
the wheels are operating totally separately from each other, and while
each one is being given the same amount of power, that does not mean
they are each turning at the same rate. One might have more internal
friction than the other, for example. So the next thing we need to do
is try to make our drive wheels follow each other somehow.  But before
we do that, let's actually learn what PID is and how to use it.
You're ready for Lesson 07.

# Try it

1. Run the starting code in this directory:
   `python -m robotpy sim --xrp`
2. Push the stick a little. The robot should still hesitate before it moves.
3. Add `kS` and `feedforward()` to `commands/arcadedrive.py`, then run again.
   The wheels should start moving as soon as the stick leaves the deadband.
4. Push almost straight forward. The robot should go almost straight, not
   veer hard to one side.

# The answer

The finished stage-1 code, already converted to the command-based framework,
is in [`stage1/`](stage1/). Compare your `commands/arcadedrive.py` against
[`stage1/commands/arcadedrive.py`](stage1/commands/arcadedrive.py). Run it
with:

```bash
cd stage1
python -m robotpy sim --xrp
```

A second stage of this lesson is planned for `stage2/`. It will replace the
hand-rolled `feedforward()` helper with WPILib's voltage-based
`SimpleMotorFeedforward`, which is the natural bridge to the closed-loop
drivetrain in Lesson 08.
