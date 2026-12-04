# Lesson 05 for `commands` framework

# What happened when you told the robot to stop 15-cm away from an obstacle in Lesson 01?

If you drove full speed toward a wall, you crashed into the wall. But
you told the robot to stop the motors when the distance sensor reached
0.15-m. Why didn't it work? Your robot was going at 100% speed until
0.15-m and then once the sensor realized it was under that distance,
it stopped sending power to the motors. It didn't **stop** them, it
just stopped pushing them. Your robot has momentum and keeps rolling,
and _smack_, it hits the wall. Yes, you could make the offset distance
larger, say 0.3 meters, but a better solution is to force the robot to
start slowing down as it approaches 0.15 meters. You already learned
about this in Lesson 04, when you did Proportional Drive: proportional
drive pushes less on the motors as you arrive closer to the stopping
point. The proportional constant `kP` is actually part of a larger control
system called **PID**.

# What is PID?

Think of PID as a feedback loop. Your brain does this all the time,
and you didn't even realize it.  When you put in a little bit of input
(move the joystick), you expect a certain outcome (robot moves). If it
doesn't move if pushed a little, then you keep pushing more until it
moves. But then if it jumps forward really quickly and you didn't want
that, you back off on the controller, and fiddle around back and
forth quickly until you found the speed you wanted. You just did PD
control on-the-fly with your brain. The robot moves **proportionally**
to how much you push forward on the controller (the **P** term). But
when it moved too fast (a large change in a short time) you pushed a
little less -- that change is a **derivative** and you subtracted
signal when the derivative was too high (the **D** term). Now let's
say you drove it forward for a while but noticed it keeps turning a
little to the right. You say to yourself "I need to push the
controller up and slightly to the left to make it go straight." You
noticed that over a long time, it wasn't behaving quite correctly and
you took the sum (or **integral**) of that behavior and corrected for
it. You just did PD control on-the-fly.  Put them all together and
that is PID.

In code, PID is a math equation for that control, where you define the
constants `kP`, `kI`, and `kD`, and a goal, like move forward 10 cm or
rotate this arm to 90 degrees. Let's use the example of the distance
sensor and stopping at 20 cm from an object. Let's work through a
numeric example. You start 0.5 m away, you define your **setpoint** as
0.2 m, and for no particular reason, you define `kP=3`. We start at
Reading 1, which is the first sensor measurement. 

* Reading 1: The robot is  at 0.5 m and the goal is 0.2 m.
  * The error is `0.5 - 0.2 = 0.3 m`
  * `kP` calculates `0.3*3` and sends 90% power. The robot rockets forward.
* Reading 2: You are now at 0.3 m.
  * The error is `0.3 - 0.2 = 0.1 m`.
  * `kP` calculates `0.1*3` and sends 30% power. The robot slows down, but
  it was already moving fast, so its momentum still carries it fast.
* Reading 3: Momentum made it overshoot and it is now at 0.1 m.
  * The error is `0.1 - 0.2 = -0.1 m`
  * `kP` calculates `-0.1*3` and sends 30% power to drive the robot
  backwards.
* Reading 4: The robot overshoots to 0.25 m.
  * The error is `0.25 - 0.2 = 0.05 m`
  * `kP` calculates 15% power to drive forward.
* Future readings: 
  * The robot drives forward, and overshoots, backs up and overshoots,
  and keeps this up until the power level is too low to overcome static
  friction. The motors whine and never stop. 

The blue curve below shows what we just described, as we try to reach the fixed distance of 0.2 meters (grey line).
![First Try at PID](images/Ex01.png)

OK, these oscillations are ridiculous, and unnecessary. Let's build in
a **tolerance** that says "if we are within this distance from our
setpoint, stop." We could use a tolerance of 2 cm (0.02 m). That stops some of
the oscillation at the end. But the speed of our first jump from
50 to 30 cm was clearly way too fast. We could lower `kP` and the robot would
move slower in that first jump. It would also move slower in every
other step. So instead, let's try to slow it down when it tries to
change its speed by a huge amount by applying a `kD` (Derivative)
term, to stop huge sudden changes. So let's imagine we have `kP` and
`kD` tuned nicely, so the robot doesn't violently overshoot anymore.
Maybe `kP` is now 2. Let's retrace the readings for the steps above:

* Reading 1: You are at 0.5 m and the goal is 0.2 m. `kP` sends 60% power and
  the robot drives forward to 0.35 m.
* Reading 2: You are now 0.15 m away.  `kP` sends 30% power and drives
  the robot forward to 0.28 m.
* Reading 3: You are now 0.08 m away. `kP` sends 16% power and drives
 the robot forward to 0.23 m.
* Reading 4: You are now 0.03 m away. `kP` sends 6% power, which is too little
  to move the robot, and the motors whine forever because they aren't within
  our 0.02-m tolerance.

The blue curve below shows what we just described, as we try to reach the fixed distance of 0.2 meters, now with a tolerance of 0.01-m (grey line).

![Second Try at PID](images/Ex02.png)

The `kI` (Integral) term is a "frustration timer" that adds up your
remaining error over time to give the motors an extra push when `kP`
alone isn't strong enough to reach the target.  Continuing directly
with the example above, here is how `kI` solves it.

* Reading 5: You are still 0.03 m away. `kI` sees an 0.03-m error and adds 1%
  extra power.
* Reading 6-10: You are still 0.03 m away. 'kI` adds another 1% extra power
  at each reading.
* Reading 11: You reach 12% power which was enough to overcome friction,
  and the robot creeps forward until it reaches less than 0.02-m distance. 

The blue curve below shows what we just described, and you can see
the `kI` term kick in that little extra boost at reading 11 to reach
the threshold. 

![Third Try at PID](images/Ex03.png)

There is a danger with using `kI` however. By the time we reach the threshold
distance, `kI` might have added in so much extra power that we still
overshoot. This is called "the integral windup". The Integral term can
be very helpful when fighting against a constant force like gravity or
to keep a flywheel spinning at an exact speed, but for driving a robot,
people often leave `kI=0`.

At this point, you might be saying to yourself "Wait a minute!
Feed-forward provides a static-friction term `S` that keeps the motor
able to turn all the time." And indeed, feed-forward can be added to
PID for this very purpose. We set a minimum power level that is _just_
enough to almost overcome static friction, and then if the `kP` term
gives 2% power, that is 2% on top of whatever was needed to overcome
internal friction, and so to motors actually turn. No need for `kI`.

# Let's use PID to make a "Virtual Bumper"

The virtual bumper is going to start slowing down the robot if the
distance sensor is less than 0.4 meters. The robot should not ever
be closer than 0.2 meters to an object, so this is our setpoint. Let's
be generous and give a threshold of 0.04 m.

VIRTUAL_BUMPER_MAX = 0.4   # start slowing down under this distance (meters)
VIRTUAL_BUMPER_MIN = 0.2   # stop/goal distance (meters)
VIRTUAL_BUMPER_TOL = 0.04  # tolerance (meters)

We need P, I, and D values. P is actually the easier one. Bear with me.
Whatever forward speed we have, we want it to begin to slow down once
the robot crosses VIRTUAL_BUMPER_MAX, and reach 0 speed at VIRTUAL_BUMPER_MIN.
Let's define `kP = 1/(VIRTUAL_BUMPER_MIN - VIRTUAL_BUMPER_MAX)` or `kP=5`
in this case.

The PIDController computes `error = setpoint - measurement` so when
the robot crosses VIRTUAL_BUMPER_MAX, `error = 0.2-0.4 = -0.2` and PID
output = `kP x -0.2` = -1. As the distance goes toward
VIRTUAL_BUMPER_MIN, PID output goes to -0. I don't like the negative
sign, so I'm going to define use the negative of the PID output.

How do we get the robot to actually stop? We use the boolean `atSetpoint()`
which returns `True` if we are within the tolerance band. If that happens,
let's manually force the pidOutput to zero, meaning stop.

Now check out this code.

```
        distance = self.getDistanceToObstacle()

        if (not math.isnan(distance)
                and distance < k.VIRTUAL_BUMPER_MAX
            ):
            pidOutput = -self.virtualBumper.calculate(distance)

            if self.virtualBumper.atSetpoint():
                pidOutput = 0.

            pidOutput = _clip(pidOutput, -1.0, 1.0)
            fwd_speed = min(pidOutput,fwd_speed)
        else:
            pidOutput = 0
```

Let's say you are driving the robot forward at full speed, so
`fwd_speed=1`. `kP=-5` so `pidOutput=1`. We take the smaller of
these: `min(1,1) = 1` and let the robot keep driving forward at
`fwd_speed=1` The next timestep, distance will be smaller, so
`pidOutput` will be less than 1 (say 0.9) and `min(0.9,1)=0.9`
and the robot slows down. It keeps slowing as it approaches the
VIRTUAL_BUMPER_MIN. If we came in at a lower speed, we would keep
driving at that lower speed until `pidOutput` was smaller than `fwd_speed`
and again the robot would slow down.

What happens if the robot crosses VIRTUAL_BUMPER_MIN? Then `pidOutput`
is less than 0, and it drives the robot backwards until it crosses VIRTUAL_BUMPER_MIN. In other words, it makes an elastic boundary and the robot
can't stay inside VIRTUAL_BUMPER_MIN distance of an object!

## How to code this.

Where should all this go? We can put them at the top of the file where
they will be used, but in preparation for more general coding, we
could also create a `constants.py` file. Let's start with the first
option. We want the virtual bumper called every time the drivebase is
called, so this has to go in `subsystems/drivetrain.py`. Go ahead and put
them there.

In WPILib there is a built-in PID controller called `wpimath.controller.PIDController` so we have to import that with the other import statements:

```
from wpimath.controller import PIDController
```

We have to instantiate (create) our bumper, and define the P,I,D
values as well as the setpoint and tolerance. Put all of this inside
the `__init__()` function so that it is all initialized.

```
self.virtualBumper = PIDController(
   1/(k.VIRTUAL_BUMPER_MIN-k.VIRTUAL_BUMPER_MAX),
    VIRTUAL_BUMPER_kI,
    VIRTUAL_BUMPER_kD,
)
self.virtualBumper.setSetpoint(VIRTUAL_BUMPER_MIN)
self.virtualBumper.setTolerance(VIRTUAL_BUMPER_TOL)
```

Now put the bumper logic code with pidOutput into the `def arcadeDrive`
function. 

You'll notice that near the top of the `subsystems/drivetrain.py`
file, there are already a few constants added right under the class
definition.  There is nothing wrong with that, but it would probably be
convenient to move all the constants to one constants.py file, so they
can all be changed easily without hunting for them. You should do that
in addition to adding the above commands.

## There is one thing missing: whining motors

We should also apply a really simple feedforward correction to the
drive motor, so that a small pidOutput value actually moves the robot.
For my robot, I found setting `kS=0.5` and using `apply_ks`
after computing the virtual bumper speed works well. 

I made a version of all the .py files in the `answers/` directory so you
can see what the final product looks like, with the virtual bumper,
feedforward, and a `constants.py` file added.

## Further work

The PID controller pushes the robot backwards very fast, and so it
tends to end up much farther from the obstacle than k.VIRTUAL_BUMPER_MIN.
Clearly this could use a lot of tuning.

In Lessons 6 and 7, we'll be going back to Gene Panov's videos for
adding a lot of button and drive commands. At the bottom of his
`subsystems/drivetrain.py` you will find a function called
`_protect_from_min_motor_speed()`, which is another way to
implement feedforward. 
