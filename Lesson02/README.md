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
control. The "S" term (sometime written `kS` in WPILib code) is the
amount of oomph (power, voltage, current, whatever) that is needed to
overcome static friction. I'll explain PID in Lesson 3. 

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

* `kV` is velocity feedforward: the poewr to keep cruising at steady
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
try that out in a bit, but first, let's try some cheap-and-dirty methods.

## Adding feedforard `kS` manually.

We have a controller sending drive values between -1 to +1 to the
drivetrain in `robot.py`'s `robotPeriodic` function:

```
    def robotPeriodic(self) -> None:
        """This function is called periodically (by default, 50 times per second)"""
        super().robotPeriodic()

        # 1. driving: take the speeds from joystick
        fwd_speed = wpimath.applyDeadband(
            -self.joystick.getRawAxis(1),
            DEADBAND
        )
        turn_speed = wpimath.applyDeadband(
            self.joystick.getRawAxis(0),
            DEADBAND
        )

        self.drivetrain.arcadeDrive(fwd_speed, turn_speed)
        self.drivetrain.periodic()  # updates odometry
```

If we want to implement a feedforward static friction term, we just need to
make sure that the two speeds `fwd_speed` and `turn_speed` are never less
than some `kS` value that we have to determine by experimentation. Right now
the speed value runs from 0.0 to 1.0. We need to remap that to run from
`kS` to 1.0, except if speed==0.0, in which case we leave it alone. We
also need to make sure that if speed is negative, it stays that way. There
are lots of ways to compute this. Here is just one:

```
def apply_ks(speed: float, ks: float = kS) -> float:
    if speed == 0.0:
        return 0.0
    return math.copysign(ks + (1.0 - ks) * abs(speed), speed)
```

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
Here is a version of that code:

```
def feedforward(fwd: float,
                turn: float,
                ks: float = kS,
                deadband: float = DEADBAND) -> tuple[float, float]:
    '''
    Applies deadband and kS feedforward to the magnitude of the
    velocity request as a vector
    '''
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

then we use it in `robotPeriodic` as
```
        fwd_speed, turn_speed = feedforward(
            -self.joystick.getRawAxis(1),
            self.joystick.getRawAxis(0),
            kS,
            DEADBAND,
            )
```

If you try it, you might notice that your robot is turning even
when you ask it to go straight forward. That is because the
wheels are operating totally separately from each other, and
while each one is being given the same amount of power, that does
not mean they are each turning at the same rate. One might have more
internal friction than the other, for example. So the next thing we need
to do is try to make our drive wheels follow each other somehow.
But before we do that, let's actually learn what PID is and how to use it.
You're ready for Lesson 3. 
