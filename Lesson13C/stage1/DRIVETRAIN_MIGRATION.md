# Lesson 13C Stage 1 — drivetrain migration reference

Scope: Stage 1 only. This is an implementation reference, not lesson text.

## Interface and units

- Driver inputs still use `arcadeDrive(forward, rotation, square=True)` with
  normalized joystick axes and positive joystick rotation to the right.
- Motion commands use `drive(forward_mps, turn_radps)`: forward is positive,
  and counterclockwise (left) is positive. Pose and wheel travel use meters.
  The gyro rate is rad/s. Camera yaw, pitch, and apparent target size are
  still in degrees; positive image yaw is right. Convert yaw to a signed
  `Rotation2d` at the command boundary.
- `drive()` applies the virtual bumper before the existing wheel-speed
  feedforward and PID loop. Even `drive(0, turn)` may request reverse if
  the bumper detects an obstacle too close. At command completion and
  interruption, use `stop()` to actually stop. Do not use `drive(0, 0)`
  or bypass the bumper via `setWheelSpeeds()`.
- Use `gyro.getRotation2d()` directly in odometry initialization, updates,
  and resets. Treating `getAngleZ()` (radians) as degrees scales the
  measured heading down by about 57×.

## Constants and tuning

“Before” means Stage 1 just before this migration. Some settings had
already been copied or adapted from Lessons 10C and 12C.

| Setting | What already existed | What changed or was added | Why |
|---|---|---|---|
| `MAX_SPEED_MPS` | Lesson 10C's `0.30 m/s` wheel-speed limit. | **Kept** at `0.30 m/s`. | Motion commands should respect the same limit as the wheel-speed loop. |
| `MAX_ANGULAR_SPEED_RADPS` | Lesson 10C's `2 × MAX_SPEED_MPS / TRACK_WIDTH_M` (about `3.87 rad/s`). | **Kept** the formula; the ported commands now use it. | It is the in-place turn rate when the wheels run at equal and opposite maximum speeds. Mixed requests still have to fit within the individual wheel limits. |
| `HEADING_KP` | `AIMTODIRECTION_kP = 0.0039`, normalized turn effort per degree. | **Replaced** with `0.0039 × MAX_ANGULAR_SPEED_RADPS / radians(1)`, about `0.865 (rad/s)/rad`. | The input is now radians and the output is rad/s. This rescales the old gain as a starting point; changing from open-loop effort to closed-loop velocity still calls for retuning. |
| `HEADING_TOLERANCE_RAD` | `AIMTODIRECTION_kAngleToleranceDegrees = 3.0`. | **Converted** to `radians(3)`. | Preserves the 3° tolerance while matching the heading PID's units. |
| `HEADING_RATE_TOLERANCE_RADPS` | `AIMTODIRECTION_kAngleVelocityToleranceDegreesPerSec = 50`, compared directly against a gyro reading in rad/s. | **Converted** to `radians(50)`. | Makes the check enforce the intended 50°/s settling threshold. |
| `MIN_TURN_RATE_RADPS` | `AIMTODIRECTION_kMinTurnSpeed = 0.15`, a floor on normalized turn effort. | **Replaced** with an optional in-place turn-rate floor, set to `0.0 rad/s`. | The old floor doesn't tell us the minimum repeatable closed-loop turn rate. A measured floor only applies outside the heading tolerance and still respects the command's cap. |
| `FOLLOW_APPROACH_SPEED_MPS` | `FollowObject` passed `fwd_speed=1.0` for timed forward steps. | **Added** a default approach request of `0.15 m/s`. | Gives the moving approach a conservative starting speed. Hold B still requests no forward motion. |
| `SEARCH_TURN_RATE_RADPS` | `FindObject` passed `+1.0` or `-1.0` for its search turns. | **Added** a `0.60 rad/s` scan rate; the signed search angle sets the direction. | Makes the scan rate explicit and starts below maximum to give the camera a better chance to see a target. |
| `FOLLOW_DRIVE_ANGLE_TOLERANCE_RAD` | `FOLLOWOBJECT_ANGLE_TOLERANCE = HORIZONTAL_FOV / 3`, in degrees. | **Converted** to `radians(HORIZONTAL_FOV / 3)`. | Keeps the same gate for starting a forward step, in the units used for heading error. |
| `POINT_TRANSLATE_KP` | `GoToPointConstants.kPTranslate = 0.067`, normalized forward effort per inch. | **Replaced** with `0.067 × MAX_SPEED_MPS / 0.0254`, about `0.79 (m/s)/m`. | The point command now converts distance error in meters to forward speed in m/s. |
| `POINT_APPROACH_RADIUS_M` | `GoToPointConstants.kApproachRadius = 2.0` inches. | **Converted** to `0.0508 m`. | Preserves the distance at which the command holds its approach heading to avoid wiggling near the target. |
| `POINT_TOLERANCE_M` | `GoToPoint` had no named distance tolerance. It used the calculated effort and `kMinTranslateSpeed = 0.3` to decide when it was close enough. | **Added** a `0.02 m` arrival tolerance for the slowdown mode and removed the old normalized minimum-effort floor. | Uses a direct distance check, consistent with Lesson 10's `DriveDistance`, instead of inferring arrival from an effort threshold. |
| `TRAJECTORY_MAX_ACCEL_MPS2` | `DriveTrajectory` defaulted to `accel=999.9`; Stage 1 already used `MAX_SPEED_MPS` for its speed default. | **Replaced** the acceleration default with `0.5 m/s²`. | Gives the generated trajectory a modest starting acceleration instead of a practically unlimited one. |

`DRIVE_kS` is **voltage**. For a nonzero speed request, feedforward adds it
to `kV × wheel speed`; dividing `kS` by `kV` does not give the minimum
controllable wheel speed. If turns stall, measure the lowest **repeatable
in-place wheel speeds under load**. For equal and opposite wheels, convert
that measured speed to `MIN_TURN_RATE_RADPS = 2 × wheel_speed / TRACK_WIDTH_M`.

## Command changes

| Command or integration point | What already existed | What changed or was added | Why |
|---|---|---|---|
| `AimToDirection` | Target heading in degrees or a supplier; hand-written P steering and a minimum normalized effort; separate angle and gyro-rate checks. | **Changed** the API to take a `Rotation2d` or supplier, `max_turn_rate_radps`, and optional `forward_speed_mps`. **Added** continuous-input WPILib PID with P only. **Kept** the two settling checks and the option to steer while moving. Ends with `stop()`. | PID handles heading wraparound at ±π. The command asks the drivetrain for an angular rate and leaves wheel effort to the drivetrain. |
| `FollowObject` | Image yaw picked a heading. It either turned in place or took a timed forward step at normalized effort `1.0`. `StopWhen` used camera angles in degrees. | **Kept** the camera calculations and `StopWhen` units. **Changed** the calls to pass a `Rotation2d` and, for approach only, a forward speed in m/s. Ends with `stop()`. | Keeps the vision interface and the hold-B aiming behavior while using the new motion interface. |
| `RotateAngle` | Positive angle in degrees; the sign of a normalized speed picked the turn direction. Completion counted rotation in either direction. | **Changed** to a signed relative angle in radians and a positive rate limit in rad/s. Checks that the robot turned the requested amount in the requested direction. Ends with `stop()`. | Makes the target angle determine direction and prevents a turn the wrong way from counting as success. |
| `FindObject` | Repeated a pause and a turn, passing normalized `±1.0`; rejected `x == 0`. | **Kept** the pause-and-turn pattern. **Changed** the call to convert the signed scan step from degrees and use `SEARCH_TURN_RATE_RADPS`. Accepts a fresh detection at `x == 0`. Ends with `stop()`. | Uses the new turn API. A target at the center of a fresh frame is a valid detection. |
| `GoToPoint` | Used inch-based coordinates, normalized drive effort, a turn-first step, and a steering correction when drifting from the initial bearing. | **Changed** coordinates to meters and signed `speed_mps` to select forward or reverse. Steering produces rad/s and the approach gain produces m/s. **Kept** the turn-first and bearing-correction logic. Ends with `stop()`. | The field coordinates now match odometry, and the outputs match the drivetrain's velocity inputs. |
| `DriveTrajectory` | Generated a path and used RAMSETE, but converted its output back to normalized arcade inputs using old drivetrain constants. Finished by checking for precisely zero computed wheel speeds. | **Kept** trajectory generation and RAMSETE. **Changed** the configuration and waypoints to SI, reused drivetrain kinematics, and passed `vx` and `omega` directly to `drive()`. Ends at the trajectory duration and calls `stop()`. | The drivetrain already accepts RAMSETE's outputs. Completion no longer depends on floating-point speed values being exactly zero. |
| `ResetXY` | Constructed an odometry pose from positional arguments `x`, `y`, and `headingDegrees`, written for the old inch-based code. | **Changed** the arguments to `x_m`, `y_m`, and `heading_rad`. **Kept** the same odometry reset operation. | Makes the pose match the drivetrain's units. Convert old inch coordinates with `× 0.0254`. |
| `DriveDistance` | Already measured encoder travel in meters and commanded speed in m/s. | **Kept** as-is. | It already uses `drive()` for motion and `stop()` when done. |
| `ArcadeDrive` | Read normalized joystick axes and called the drivetrain's joystick entry point. | **Kept** as-is. | The joystick interface still expects values from −1 to +1. |
| Tail wag | A servo command sequence, independent of chassis velocity. | **Kept** the sequence. | There are no drivetrain units to migrate. |
| Drivetrain odometry | Fed raw radians into `Rotation2d.fromDegrees()` at setup, update, and reset. | **Changed** all three paths to pass `gyro.getRotation2d()` directly. | Prevents the measured heading from being scaled down by about 57×. |
| `RobotContainer` bindings | The A/B bindings were defined but `configureButtonBindings()` was not called. The left stick already had a default drive command. | **Registered** the existing bindings and gated them to enabled teleop. **Kept** the default stick drive. | Makes A wag and B aim via the normal entry point, without enabling those bindings in autonomous. |

Stage 1 registers its existing teleop bindings: **B** tests in-place vision
aiming, **A** wags the arm, and the left stick remains the default drive.
No autonomous route is selected in Stage 1.
