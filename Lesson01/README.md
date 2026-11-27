# Super simple Python code to get XRP robot working with joystick and odometry.
e
This code goes with the video https://youtu.be/doHw68EDf84?si=42V_fk2upLhxCt7r
and is just a clone of github.com/epanov1602/XRPSuperSimple but with
my own comments in the README. 

# Things to try:

## Joystick controls

The joystick may show on the simulator that it never actually
reaches `0.0`, so this is where a deadband comes in. In this code, the
drive is defined in `drivetrain.py` under the class `Drivetrain`. The
actual drive is defined as `self.drive = DifferentialDrive()` and
`DifferentialDrive` is a child class of the parent
`RobotDriveBase`. Ths parent class automatically comes with a deadband
of `0.02`.  You can increase this by calling
`self.drive.setDeadband(NewValue)` to apply that to all drive inputs. Easy!
Or you can challenge yourself further by using the build in command
`wpimath.applyDeadband()` on the `fwd_speed` and `turn_speed` variables
in `robot.py`.

Another juicy little gem is that command `arcadeDrive`
in the `Drivetrain` class is just a convenience call to `self.drive.arcadeDrive`, another build-in child class of WPILib's `RobotDriveBase`. The authors
included a 3rd option to this function:

```def arcadeDrive(xSpeed, zRotation, squareInputs=True)```

That boolean at the end uses the square of your speed and rotation values,
to essentially decrease the input sensitivity at low speeds. That means
if your joystick reads 0.1, the drive is receiving 0.01. So you can try
turning this off by changing the function that calls `arcadeDrive` to
set `squareInputs=False`.

## Distance sensor:

Wouldn't it be nice to use the distance sensor to stop a collision before
it happens? You can with a very simple addition to the code.
Everything in `robotPeriodic` is called 50 times per second, so why
not check whether there is anything within a threshold distance of the
sensor, and stop the robot if there is? The drivetrain has a function
`getDistanceToObstacle()` that returns the sensor distance in meters.
If you look at the code, you'll see that it has been written to return
`math.nan` if the distance is larger than 0.5 m. You can change that if you
like.

In the `robotPeriodic` you can put a line that says "if the value of
`getDistanceToObstacle()` is less than X, stop the robot" with the following:

```
    if self.drivetrain.getDistanceToObstacle < 0.2 and fwd_speed > 0:
        fwd_speed = 0.
```

Note that we only want to stop the robot from moving **forward** but
not stop it altogether, otherwise it could never back up! Also note,
setting the threshold value of 0.2 m here is bad coding if you are
trying to make a huge system that lots of people can work on. It is
never a good idea to hardcode values that someone might want to change
(same with the deadband). It's a much better idea to define constants
in a special constants.py file that is imported, or at a minimum, put
the values at the top of your .py file (after the imports) and then
use the variable names later. Many people write constants in all-caps
when they have been defined at the top of the file, as a clue
to the reader to go look there to change it. So you could edit the `robot.py`
file so the top reads

```
...
os.environ["HALSIMXRP_PORT"] = "3540"

DEADBAND = 0.1

class MyRobot(wpilib.TimedRobot):
...
```

