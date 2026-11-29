# Adding new functions to the XRP robot

Follow along with https://www.youtube.com/watch?v=IMcCfoPA8P4

# The file structure has changed!!!

Note that in Lessons01 and 02, there was only a `robot.py` file, and
the functions we were writing were all located within the
`RobotPeriodic` function. In Lesson03 and beyond, these have been divided
up extensively into different command folders and a `robotcontainer.py`
file that defines how to call them. Here is the architecture and a few of the main commands in each system. 

Here is the architecture of Lesson02:

* `robot.py`
  * class `MyRobot(wpilib.TimedRobot)`
    * `robotInit()`:  creates joystick, drivetrain.Drivetrain(), arm.Arm()
    * `robotPeriodic()`: reads joystick, applies deadband, obstacle-avoidance check, drivetrain.arcadeDrive(), drivetrain.periodic()
    * `teleopInit(), teleopPeriodic()`: not used
    * `autonomousInit(), autonomousPeriodic()`: not used
* `drivetrain.py`
  * class `Drivetrain(commands2.Subsystem)`
    * ` __init__()`: sets up `XRPMotor`,`Encoder`,`XRPGyro`,`DifferentialDrive`, etc.
    * `periodic()`: updates odometry, publishes to `SmartDashboard`
    * `arcadeDrive(fwd,rot)`: drives robot
    * Encoders, odometry, sensors
* `arm.py`
  * `__init__()`: creates `xrp.XRPServo`
  * `setAngle()`: moves servo
  
If you look carefully now, you will see the architecture in Lesson03 and
beyond is quite different:

* `robot.py`
  * class `MyRobot(wpilib.TimedCommandRobot)`: runs `robotPeriodic()` itself
    * `robotInit()`:  creates `RobotContainer`
    * `autonomousInit()`: gets/schedules autonomous commands
    * `teleopInit()`: cancels autonomous, calls `container.teleopInit()`
* `robotcontainer.py`
 * class RobotContainer`: central wiring for subsystems, controls, and autonomous
   * `__init__()`: creates `Drivetrain`, `Arm`, `CommandXboxController`, calls `configureButtonBindings()`
x   * `configureButtonBindings()`: maps joystick to commands, sets drivetrain default command to `ArcadeDrive`
   * `getAutonomousCommand()`: builds `InstantCommand`
   * `teleopInit()`: resets drivetrain odometry
* `subsystems/drivetrain.py`
  * class `Drivetrain(commands2.Subsystem)`
    * `__init__()`: motors, encoders, gyro, sensors, odometry, speed states
    * periodic() - updates odometry; publishes pose/sensor data to SmartDashboard
    * arcadeDrive(fwd, rot, square=False) - squares inputs, converts to left/right speeds, applies max acceleration, applies min-motor-speed protection
    * stop()
    * `getDistanceToObstacle()`
    * `getPose()`
    * `getLocation()`
    * `getHeading()`
    * Encoders, get acceleration, get gyros, reset things. 
* `subsystems/arm.py`
  * `Arm(commands2.Subsystem)`
    * `__init__(initialAngle)` creates xrp.XRPServo and sets initial angle.
    * `setAngle(degrees)`
* `subsystems/stopwatch.py`
  * `Stopwatch(commands2.Subsystem)`
    * `__init__(name)`
    * `periodic()`
    * `start()`
    * `stop()`
* `commands/arcadedrive.py`
  * `ArcadeDrive(commands2.Command)`: default teleop drive command
    * `__init__(drive, forward, rotation)`: stores callables
    * `execute()`: calls `drive.arcadeDrive(forward(), rotation(), square=True)`
* `commands/drivedistance.py`
  * `DriveDistance(commands2.Command)`: custom command to drive a certain distance
    * `__init__(speed, inches, drivetrain)`
    * `initialize()`
    * `execute()`
    * `end(interrupted)`
    * `isFinished()`
* `commands/rotateangle.py`
  * `RotateAngle(commands2.Command)`: custom command to rotate a certain distance
    * `__init__(speed, degrees, drivetrain)`
    * `initialize()`
    * `execute()`
    * `end(interrupted)`
    * `isFinished()`
* `commands/aimtodirection.py`
  * `AimToDirection(commands2.Command)`: custom command to aim at a given direction
    * `__init__(degrees, drivetrain, speed, fwd_speed)`
    * `initialize()`
    * `execute()`
    * `end(interrupted)`
    * `isFinished()`
* `commands/gotopoint.py`
  * `GoToPoint(commands2.Command)`: custom command to drive to a point. 
    * `__init__(x, y, drivetrain, speed, slowDownAtFinish)`
    * `initialize()`
    * `execute()`
    * `end(interrupted)`
    * `isFinished()`

