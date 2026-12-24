# Lesson 01: Super simple Python code to get XRP robot working with joystick and odometry.

This code goes with the video https://youtu.be/doHw68EDf84
and is just a clone of github.com/epanov1602/XRPSuperSimple but with
my own comments in the README.

In the video, Dr. Panov calls the controller `j0`, short for “joystick
zero.” I call it `self.controller` here so you can tell what it is at a
glance. It still uses Driver Station port 0.

Notes: If your Pycharm window does not have drop down menus like
"robotpy-sim" and "robotpy-sync", an easy workaround is to use the
command-line interface (CLI, also sometimes called "terminal window"
at the bottom of the screen. You type `python -m robotpy sync" to
accomplish the same thing as Dr. Panov's robotpy-sync button. And
you type `python -m robotpy sim --xrp` to control the robot. Be sure you are
on the robot's wifi or the code will bomb. 

# After the video is over, do these exercises:

## Joystick controls

The joystick may show on the simulator that it never actually
reaches `0.0`, so this is where a deadband comes in. In this code, the
drive is defined in `drivetrain.py` under the class `Drivetrain`:

```python
class Drivetrain(commands2.Subsystem):
    .
    .
    .
        # Set up the differential drive controller and differential drive odometry                                     
        self.drive = DifferentialDrive(self.leftMotor, self.rightMotor)
```

`DifferentialDrive` is a child class of the parent
`RobotDriveBase`. Ths parent class automatically comes with a deadband
of `0.02`.  You can increase this to 0.1 adding this command as the very next line:

```
    self.drive.setDeadband(0.1)
````

Easy! Or you can challenge yourself further by using the build-in command
`wpimath.applyDeadband()` on the `fwd_speed` and `turn_speed` variables
in `robot.py`. First, you have to add `import wpimath` to the other import statements at the top of `robot.py`. Then, find the lines that define fwd_speed and turn_speed and edit them like this:
```
        # 1. driving: take the speeds from joystick                            
        fwd_speed = wpimath.applyDeadband(
            -self.controller.getRawAxis(1),
            0.1
        )
        turn_speed = wpimath.applyDeadband(
            self.controller.getRawAxis(0),
            0.1
        )
```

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
    if self.drivetrain.getDistanceToObstacle < 0.15 and fwd_speed > 0:
        fwd_speed = 0.
```

Note that we only want to stop the robot from moving **forward** but
not stop it altogether, otherwise it could never back up! Also note,
setting the threshold value of 0.15 m here is bad coding if you are
trying to make a huge system that lots of people can work on. It is
never a good idea to hardcode values that someone might want to change
(same with the deadband). It's a much better idea to define constants
in a special constants.py file that is imported, or at a minimum, put
the values at the top of your .py file (after the imports) and then
use the variable names later. Many people write constants in all-caps
when they have been defined at the top of the file, as a clue
to the reader to go look there to change it. 

## Make the arm move

You know, we have this arm on the robot. We should really do something with it. In fact, 
we've even defined the arm in our `robot.py` already as `self.arm` so all we need to 
do is learn how to make a specific joystick button cause a specific action. We'll do 
a lot more of that in later lessons, but for now here is a quick and dirty way. Buttons
on the joystick might be labeled "A" and "X" but they map to unique integers. A quick look 
on google says button 1 is "A", 2 is "B", 3 is "X", and 4 is "Y". 

Our controller is called `self.controller` and it has an internal function `getRawButton(J)` that returns a `True`
value if button `J` is pressed. So we can add these lines toward the end of the `robotPeriodic` function:

```python
    def robotPeriodic(self) -> None:
        """This function is called periodically (by default, 50 times per second)"""
        super().robotPeriodic()

        # 1. driving: take the speeds from joystick                            
        fwd_speed = -self.controller.getRawAxis(1)
        turn_speed = self.controller.getRawAxis(0)
        self.drivetrain.arcadeDrive(fwd_speed, turn_speed)

        if self.controller.getRawButton(1):      # raise if "A" is pressed
            self.arm.setAngle(90)
        else:    # lower if "A" is released. 
            self.arm.setAngle(0)

        self.drivetrain.periodic()  # updates odometry
```
Try that out and see what happens. 

In this lesson and all future ones, you will find an `answers/` directory where I have put my implementations of all these commands. That way if you aren't sure what to do from the prompts here, you can see them in action in the actual files in that directory. 
