# Adding new functions and command-based instribution to the XRP robot

This is straight out of Gene Panov's lessons. Please watch the video
at https://www.youtube.com/watch?v=IMcCfoPA8P4

You don't need to download his code from github, it is already in this
directory's folder, as well as everything he says to add in the
answers/` directory. `

## The file structure has changed again!

We are continuing with the commands-style codebase, and now Gene 
has added a LOT of functionality that he will discuss in this and the
next lesson. 

* `subsystems/drivetrain.py`
  * class `Drivetrain(commands2.Subsystem)`
* `subsystems/arm.py`
  * `Arm(commands2.Subsystem)`
* `subsystems/stopwatch.py`
  * `Stopwatch(commands2.Subsystem)`
* `commands/arcadedrive.py`
  * `ArcadeDrive(commands2.Command)`: default teleop drive command
* `commands/drivedistance.py`
  * `DriveDistance(commands2.Command)`: custom command to drive a certain dist* `commands/rotateangle.py`
  * `RotateAngle(commands2.Command)`: custom command to rotate a certain distance
* `commands/aimtodirection.py`
  * `AimToDirection(commands2.Command)`: custom command to aim at a given direction
* `commands/gotopoint.py`
  * `GoToPoint(commands2.Command)`: custom command to drive to a point. 

