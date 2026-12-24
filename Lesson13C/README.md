# Let's made an even better doggie than Lesson 10

In Lesson 12, we added basic camera vision and were able to spin to
follow person's face. The XRP robot turns slowly, in tiny bursts,
which isn't very sophisticated. And then it doesn't do anything
else. Let's update Lessons 10 and 12 so that the robot turns to find a
person, drives a little way toward them, and when they smile, it wags
its tail. Then it backs up a bit, turns again to look for a person,
and repeats. It's a great demo for a group of people.

Think for a moment about what we will need to accomplish this...

Are you ready?

### Here is my answer:

* A PID controller for turning, that can make bigger turns when the
face is far from the center, pause for a second to make a new
measurement, and repeat.  That will be a lot smoother than the
"bang-bang" method we have currently.

* A separate method to turn to find a person, so we can deal with blur.

* In both cases, we will have to test how fast the robot can turn and
still be able to detect a face, so there will be some hands-on
  experimentation. Use **VGA (640 × 480)** at the camera for these tests.

  The [Lesson 11 camera sketch](../Lesson11/CameraWebServer/CameraWebServer.ino) defaults to VGA. Upload it to make VGA the setting after every reset.
  To try VGA without uploading, select it in the camera web page's
  resolution control, then close the browser stream before launching
  Stage 1. The sideways camera's preview is **480 × 640** because
  Stage 1 rotates the image after correcting lens distortion. Use
  calibration values measured on a landscape 640 × 480 frame.

* The actual drive sequence

   - Detect a face, center the face, then drive forward
   - Detect a face, then drive forward and center it simulatenously?
   - Detect a face, center the face, then drive forward making sure we keep the
   face centered

* Another object detector for facial expressions

* Chained commands that depend on each other, like detecting a face and a smile?

## Why bother? Because you might need an autonomous command sequence like

* Find an april tag

* Depending on which one it is, perform different actions.
   - Nothing
   
   - For tag 21 or 32, drive up to the tag but stop 11 inches away, and
   drop a ball
   
   - For tag 9 or 17, drive up to the tag and pick up a ball. Maybe
   keep your camera on a human player and don't drive away until they
   give you a thumb's up signal.

--------

# Stage 1

**Objective: PID controller for turning, fix units**

Copy in the code base from Lesson10C/answers or the one you made. Then
update that code base with the camera-vision codes and associated
files we needed for Lesson12C. Basically we need the PID drive and
tail wagging from Lesson 10, along with the camera subsystems and
commands from Lesson 12.  Now make sure that you can make Button B
turn the robot toward your face when you point the robot at yourself,
like we did for Lesson 12. This means you have to update the code from
Lesson 12 to use the drivebase from Lesson 10.

### Rotating the camera

In preparation for this task, I flipped my camera on its side so that
its field of view is 46(H) by 59 (V). Unfortunately, the ESP32S3 board
doesn't have a built-in way to handle this orientation and return to you
a "portrait" oriented image. We could implement it in the Arduino code,
but it is just as easy to handle in our subsystems. `subsystems/cvcamera.py`
is what interacts with the camera stream, and down at the very bottom
of that file is the function `_next_frame(self)`. We can use OpenCV's
built-in command to rotate an image before we save it by adding one line:
```
        if success:
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE) # rotate frame
            with self._lock:
                self.frame = frame
                self.frame_index += 1
        return success
```

### Correct units

The drivetrain we built in Lesson 10 uses units of meters for
distance, and m/s for speed.  The drivetrain and robotcontainer
commands from Lesson 12 (which uses things from Lessons 4-5) were all
in inches for distance, and units of +1 to -1 for speed, which is
based on the maximum speeds of the motors. So we need to do a sanity
check and make sure we aren't going to get in trouble mixing the two
here. Our max speed is set as `constants.MAX_SPEED_MPS = 0.30` or
30 cm/s (about 1 foot/sec).

In `commands/aimtodirection.py`, the `AimToDirection()` command uses
`speed=1.0` by default for the rotation speed. This name does a
poor job of telling us what it actually is, and doesn't do a very good job
of making this lesson's code base future proof.

### PID control

Inspecting the code, the PID controller that Dr. Panov manually coded
uses a proportional turn speed that actually doesn't care what
self.speed is. It uses the larger of `k.AIMTODIRECTION_kP *
abs(degreesRemaining)` or `k.AIMTODIRECTION_kMinTurnSpeed`. So that
means we need to change both of these constants, and probably cap the
maximum value of the turn speed at `k.MAX_ANGULAR_SPEED_RADPS`. Below
is a table of everything I changed in merging the two lessons, which
you'll find in the `stage1/` directory. I also made this an actual PID
control subsystem.

### Moving Constants

`commands/aimtodirection.py` has a number of constants hard-coded into
the code. I tried to move them all into the constants.py file, and
also renamed some so they made more sense.  Remember to `import
constants as k` in each .py file when you do this, and change the
constant names accordingly.


### Constants and variable changes

Here is a table of changes to constants and variable names. I'm not saying
you have to do it this way, I just wanted to try to future-proof Dr.
Panov's code. 

| Constant or variable name | What already existed | What changed or was added | Why |
|---|---|---|---|
| `HEADING_KP` | `kP = 0.0039`, normalized turn effort per degree. | **Replaced** with `0.0039 × MAX_ANGULAR_SPEED_RADPS / radians(1)`, about `0.865 (rad/s)/rad`. | The input is now radians and the output is rad/s. This rescales the old gain as a starting point; changing from open-loop effort to closed-loop velocity still calls for retuning. |
| `HEADING_TOLERANCE_RAD` | `kAngleToleranceDegrees = 3.0`. | **Converted** to `radians(3)`. | Preserves the 3° tolerance while matching the heading PID's units. |
| `HEADING_RATE_TOLERANCE_RADPS` | `kAngleVelocityToleranceDegreesPerSec = 50`, compared directly against a gyro reading in rad/s. | **Converted** to `radians(50)`. | Makes the check enforce the intended 50°/s settling threshold. |
| `MIN_TURN_RATE_RADPS` | `kMinTurnSpeed = 0.15`, a floor on normalized turn effort. | **Replaced** with an optional in-place turn-rate floor, set to `0.0 rad/s`. | The old floor doesn't tell us the minimum repeatable closed-loop turn rate. A measured floor only applies outside the heading tolerance and still respects the command's cap. |
| `FOLLOW_APPROACH_SPEED_MPS` | `FollowObject` passed `fwd_speed=1.0` for timed forward steps. | **Added** a default approach request of `0.15 m/s`. | Gives the moving approach a conservative starting speed. Hold B still requests no forward motion. |
| `SEARCH_TURN_RATE_RADPS` | `FindObject` passed `+1.0` or `-1.0` for its search turns. | **Added** a `0.60 rad/s` scan rate; the signed search angle sets the direction. | Makes the scan rate explicit and starts below maximum to give the camera a better chance to see a target. |
| `FOLLOW_YAW_TOLERANCE_RAD` | `FOLLOWOBJECT_ANGLE_TOLERANCE = HORIZONTAL_FOV / 3`, in degrees. | **Converted** to `radians(HORIZONTAL_FOV / 3)`. | Keeps the same gate for starting a forward step, in the units used for heading error. |
| `POINT_TRANSLATE_KP` | `GoToPointConstants.kPTranslate = 0.067`, normalized forward effort per inch. | **Replaced** with `0.067 × MAX_SPEED_MPS / 0.0254`, about `0.79 (m/s)/m`. | The point command now converts distance error in meters to forward speed in m/s. |
| `POINT_APPROACH_RADIUS_M` | `GoToPointConstants.kApproachRadius = 2.0` inches. | **Converted** to `0.0508 m`. | Preserves the distance at which the command holds its approach heading to avoid wiggling near the target. |
| `POINT_TOLERANCE_M` | `GoToPoint` had no named distance tolerance. It used the calculated effort and `kMinTranslateSpeed = 0.3` to decide when it was close enough. | **Added** a `0.02 m` arrival tolerance for the slowdown mode and removed the old normalized minimum-effort floor. | Uses a direct distance check, consistent with Lesson 10's `DriveDistance`, instead of inferring arrival from an effort threshold. |
| `POINT_ALIGN_YAW_RAD` | Lesson 12C used a hard-coded `45°` threshold; Stage 1 called it `TURN_FIRST_ANGLE_RAD` in `gotopoint.py`. | **Moved and renamed** in `constants.py`; still `radians(45)`. | Sets how close the robot must be to the target yaw before it starts driving. |
| `POINT_YAW_CAP_RAD` | Lesson 12C capped the extra correction at `±20°`; Stage 1 called the limit `MAX_BEARING_CORRECTION_RAD`. | **Moved and renamed** in `constants.py`; still `radians(20)`. | Limits the extra yaw correction while driving so the robot is less likely to swing back and forth. |
| `POINT_YAW_GAIN` | Lesson 12C used `kOversteerAdjustment = 0.5`; Stage 1 called it `OVERSTEER_GAIN`. | **Moved and renamed** in `constants.py`; still `0.5` (unitless). | Uses half the change from the initial target yaw as extra steering correction before applying the cap. |

### Command changes

| Command or integration point | What already existed | What changed or was added | Why |
|---|---|---|---|
| `AimToDirection` | Target heading in degrees or a supplier; hand-written P steering and a minimum normalized effort; separate angle and gyro-rate checks. | **Changed** the API to take a `Rotation2d` or supplier, `max_turn_rate_radps`, and optional `forward_speed_mps`. **Added** continuous-input WPILib PID with P only. **Kept** the two settling checks and the option to steer while moving. Ends with `stop()`. | PID handles heading wraparound at ±π. The command asks the drivetrain for an angular rate and leaves wheel effort to the drivetrain. |
| `FollowObject` | Image yaw picked a heading. It either turned in place or took a timed forward step at normalized effort `1.0`. `StopWhen` used camera angles in degrees. | **Kept** the camera calculations and `StopWhen` units. **Changed** the calls to pass a `Rotation2d` and, for approach only, a forward speed in m/s. Ends with `stop()`. | Keeps the vision interface and the hold-B aiming behavior while using the new motion interface. |
| `RotateAngle` | Positive angle in degrees; the sign of a normalized speed picked the turn direction. Completion counted rotation in either direction. | **Changed** to a signed relative angle in radians and a positive rate limit in rad/s. Checks that the robot turned the requested amount in the requested direction. Ends with `stop()`. | Makes the target angle determine direction and prevents a turn the wrong way from counting as success. |
| `FindObject` | Repeated a pause and a turn, passing normalized `±1.0`; rejected `x == 0`. | **Kept** the pause-and-turn pattern. **Changed** the call to convert the signed scan step from degrees and use `SEARCH_TURN_RATE_RADPS`. Accepts a fresh detection at `x == 0`. Ends with `stop()`. | Uses the new turn API. A target at the center of a fresh frame is a valid detection. |
| `GoToPoint` | Used inch-based coordinates, normalized drive effort, a turn-first step, and a steering correction based on the change from the initial target yaw. | **Changed** coordinates to meters and signed `speed_mps` to select forward or reverse. Steering produces rad/s and the approach gain produces m/s. **Kept** the turn-first and yaw-correction logic. Ends with `stop()`. | The field coordinates now match odometry, and the outputs match the drivetrain's velocity inputs. |
| `DriveTrajectory` | Generated a path and used RAMSETE, but converted its output back to normalized arcade inputs using old drivetrain constants. Finished by checking for precisely zero computed wheel speeds. | **Kept** trajectory generation and RAMSETE. **Changed** the configuration and waypoints to SI, reused drivetrain kinematics, and passed `vx` and `omega` directly to `drive()`. Ends at the trajectory duration and calls `stop()`. | The drivetrain already accepts RAMSETE's outputs. Completion no longer depends on floating-point speed values being exactly zero. |
| `ResetXY` | Constructed an odometry pose from positional arguments `x`, `y`, and `headingDegrees`, written for the old inch-based code. | **Changed** the arguments to `x_m`, `y_m`, and `heading_rad`. **Kept** the same odometry reset operation. | Makes the pose match the drivetrain's units. Convert old inch coordinates with `× 0.0254`. |
| Drivetrain odometry | Fed raw radians into `Rotation2d.fromDegrees()` at setup, update, and reset. | **Changed** all three paths to pass `gyro.getRotation2d()` directly. | Prevents the measured heading from being scaled down by about 57×. |
| `RobotContainer` bindings | The A/B bindings were defined but `configureButtonBindings()` was not called. The left stick already had a default drive command. | **Registered** the existing bindings and gated them to enabled teleop. **Kept** the default stick drive. | Makes A wag and B aim via the normal entry point, without enabling those bindings in autonomous. |
