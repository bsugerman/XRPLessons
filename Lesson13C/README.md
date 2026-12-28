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

**Stage 1**

* A PID controller for turning, that can make bigger turns when the
face is far from the center, pause for a second to make a new
measurement, and repeat.  That will be a lot smoother than the
"bang-bang" method we have currently.

* A separate method to turn to find a person, so we can deal with blur.

* In both cases, we will have to test how fast the robot can turn and
still be able to detect a face, so there will be some hands-on
  experimentation. Use **VGA (640 x 480)** at the camera for these tests.

Note: The [Lesson 11 camera
  sketch](../Lesson11/CameraWebServer/CameraWebServer.ino) defaults to
  SVGA. You need to edit and redeploy it to make VGA the setting after
  every reset.  To try VGA without uploading, select it in the camera
  web page's resolution control, then close the browser stream before
  launching Stage 1.

**Stage 2**

* Detect a face and drive forward to the person. 

**Stage 3**

* Rotate in place until it finds a person, then drive up to them.

## Stage 4**

* Add another object detector for facial expressions, and make the tail wag
when the person smiles after the robot drives up to them. 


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

# Stage 0

When I first wrote this lesson, I copied in the code base from
`Lesson10C/answers` and then added in the the camera-vision codes and
associated files we needed for Lesson12C. But I noticed a lot of small
inconsistencies that sent me down a huge rabbit hole. And since this
is what generally happens when you try to use to different pieces of
code, even if they are written for the same architecture, I figured I
would take a page or two to explain what I needed to do to create the
base system in `Lesson13C`.

### Correct units

The drivetrain we built in Lesson 10 uses units of meters for
distance, and m/s for speed.  The drivetrain and robotcontainer
commands from Lesson 12 (which uses things from Lessons 4-5) were all
in inches for distance, and units of +1 to -1 for speed, which is
based on the maximum speeds of the motors. So we need to do a sanity
check and make sure we aren't going to get in trouble mixing the two
here. Our max speed is set as `constants.MAX_SPEED_MPS = 0.30` or
30 cm/s (about 1 foot/sec).

### Putting Constants in `constants.py`

`Lesson12C/commands/aimtodirection.py` has a number of constants
hard-coded into the code. I started to move them all into the
constants.py file, and started to get confused about what each one
meant. Part of defining constants is using a consistent vocabulary,
and this seemed like a good time to pause, come up with one, and then
document the changes. While I was doing that, I realised that the
proportional controller that Dr. Panov manually coded in
`commands/aimtodirection.py` uses a proportional turn speed that
actually doesn't care what self.speed is. It uses the larger of the
constants `kP * abs(degreesRemaining)` or `kMinTurnSpeed`. So that
means we need to change both of these constants to work with the drive
from `Lesson10C` and probably cap the maximum value of the turn speed
at `MAX_OMEGA_RADPS`.

### Variable and Function names

While I was moving constants in `aimtodirection.py`, I realized the
`AimToDirection()` command uses `speed=1.0` by default for the
**rotation** speed.  As long as we are going to change this variable
name, we might as well consider all the variables, constants, and
function names.  

### Constants and variable changes

The world of rotational motion has too many names for the same
thing. "Bearing," "Heading," "Direction," and "Yaw" all mean
essentially the same thing. I've decided to use "Yaw": when we
describe the oritientation of an airplane, we use "Pitch," "Yaw,", and
"Roll" ![](images/PYR.png) For this project, **yaw** is how nuch the
robot has turned, **pitch** is the angle of the camera above
horizontal, and if the robot has **roll** then someone turned it on
its side.  In terms of how fast you spin, "Angular speed" and
"rotational speed" are a little wordy, so I nerded out and decided to
use their greek symbol "omega."

Here is a table of changes to constants and variable names. I'm not saying
you have to do it this way, I just wanted to try to make a sensible
amalgamation of Dr. Panov's and my codes. 

| Constant or variable name | What already existed | What changed or was added | Why |
|---|---|---|---|
| `YAW_KP` | `kP = 0.0039`, normalized turn effort per degree. | **Rescaled** to `0.0039 × MAX_OMEGA_RADPS / radians(1)`, about `0.117 (rad/s)/rad` with the current 30°/s cap. | The hand-written P controller now converts yaw error in radians to an omega request in rad/s. |
| `YAW_TOLERANCE_RAD` | `kAngleToleranceDegrees` used degrees. | **Set** to `radians(3)`. | Defines how close the robot must be to the target yaw. |
| `OMEGA_TOLERANCE_RADPS` | The Lesson 12 command used a gyro-rate settling check. | **Set** to `radians(30)`. | Compares the measured omega and the threshold in the same units. |
| `FOLLOW_APPROACH_SPEED_MPS` | `FollowObject` passed `fwd_speed=1.0` for timed forward steps. | **Added** a default approach request of `0.15 m/s`. | Gives the moving approach a conservative starting speed. Hold B still requests no forward motion. |
| `SEARCH_OMEGA_RADPS` | `FindObject` passed `+1.0` or `-1.0` for its search turns. | **Set** to `0.60 rad/s`, capped by `MAX_OMEGA_RADPS`. | Gives search turns a speed request in drivetrain units. |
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
| `AimToDirection` | Target heading in degrees or a supplier; hand-written P steering and a minimum normalized effort. | **Kept** the hand-written P calculation. The command takes a `Rotation2d` or supplier, `max_omega_radps`, and optional `forward_speed_mps`. Ends with `stop()`. | Subtracting the two rotations handles yaw wraparound. The command requests omega in rad/s and leaves wheel effort to the drivetrain. |
| `FollowObject` | Image yaw picked a heading. It either turned in place or took a timed forward step at normalized effort `1.0`. `StopWhen` used camera angles in degrees. | **Kept** the camera calculations and `StopWhen` units. **Changed** the calls to pass a `Rotation2d` and, for approach only, a forward speed in m/s. Ends with `stop()`. | Keeps the vision interface and the hold-B aiming behavior while using the new motion interface. |
| `RotateAngle` | Positive angle in degrees; the sign of a normalized speed picked the turn direction. Completion counted rotation in either direction. | **Changed** to a signed relative angle in radians and a positive rate limit in rad/s. Checks that the robot turned the requested amount in the requested direction. Ends with `stop()`. | Makes the target angle determine direction and prevents a turn the wrong way from counting as success. |
| `FindObject` | Repeated a pause and a turn, passing normalized `±1.0`; rejected `x == 0`. | **Kept** the pause-and-turn pattern. **Changed** the call to convert the signed scan step from degrees and use `SEARCH_OMEGA_RADPS`. Accepts a fresh detection at `x == 0`. Ends with `stop()`. | Uses the new turn API. A target at the center of a fresh frame is a valid detection. |
| `GoToPoint` | Used inch-based coordinates, normalized drive effort, a turn-first step, and a steering correction based on the change from the initial target yaw. | **Changed** coordinates to meters and signed `speed_mps` to select forward or reverse. Steering produces rad/s and the approach gain produces m/s. **Kept** the turn-first and yaw-correction logic. Ends with `stop()`. | The field coordinates now match odometry, and the outputs match the drivetrain's velocity inputs. |
| `DriveTrajectory` | Generated a path and used RAMSETE, but converted its output back to normalized arcade inputs using old drivetrain constants. Finished by checking for precisely zero computed wheel speeds. | **Kept** trajectory generation and RAMSETE. **Changed** the configuration and waypoints to SI, reused drivetrain kinematics, and passed `vx` and `omega` directly to `drive()`. Ends at the trajectory duration and calls `stop()`. | The drivetrain already accepts RAMSETE's outputs. Completion no longer depends on floating-point speed values being exactly zero. |
| `ResetXY` | Constructed an odometry pose from positional arguments `x`, `y`, and `headingDegrees`, written for the old inch-based code. | **Changed** the arguments to `x_m`, `y_m`, and `heading_rad`. **Kept** the same odometry reset operation. | Makes the pose match the drivetrain's units. Convert old inch coordinates with `× 0.0254`. |
| Drivetrain odometry | Fed raw radians into `Rotation2d.fromDegrees()` at setup, update, and reset. | **Changed** all three paths to pass `gyro.getRotation2d()` directly. | Prevents the measured heading from being scaled down by about 57×. |
| `RobotContainer` bindings | The A/B bindings were defined but `configureButtonBindings()` was not called. The left stick already had a default drive command. | **Registered** the existing bindings and gated them to enabled teleop. **Kept** the default stick drive. | Makes A wag and B aim via the normal entry point, without enabling those bindings in autonomous. |

# Stage 1

**Objective: PID controller for turning**

`AimToDirection()` uses a hand-written proportional controller. We've
used the WPILib's PID controller already, so let's change `AimToDirection()`
to do that as well. I've called mine `self.yaw_pid` using the constant
`k.KAW_KP` and keeping the `D` and `I` terms zero (for now). 


### The "B" button overshoots if we don't slow down the turning rate

Using the PID controller, the robot would wildly overshoots trying to
point at my face. No matter how much "PID" tuning I did (including
adding `D` and `I` terms), I could never slow it down enough. I also
tried lowering the `k.MAX_OMEGA_RADPS` to an absurdly small number
below 1 deg/sec, and it didn't slow down the angular speed nor help
with this overshoot problem.

I finally figured it out: the motors we are using have to overcome a
lot of static friction to spin, and once they do spin, they spin
pretty fast. Early on, we added feedforward and the `DRIVE_kS` term to
overcome statis friction.  Lowering `DRIVE_kS` just means the motors
whine more before they spin. But once they start spinning, they spin
pretty fast.  Lowering `DRIVE_kP` has a minimal effect, since the
proportional term is just to control the angular velocity once we
overcome static friction. As I just said, once they spin, their
slowest spin speed is still pretty fast. The solution here is to do
"pulse width modulation," or a "bang bang" controller where you turn
the motor on and off rapidly. That's quite different from what
Lesson12 does, where the pause between turns is quite long. Our motors
are already using pulse-width modulation to run in the first place,
and I didn't feel like editing that. So instead I've done a sneaky
hack: We know that every `periodic()` function runs about once per 20
ms. What if we let it turn the robot for _N_ updates, then pause once?
I put a counter into the `initialize()` function of `AimToDirection`,
and then in `execute`, I issue `self.drivetrain.stop()` every
`k.SEARCH_TURN_DUTY_CYCLE` updates. Bingo!  Works pretty well. I'm
allowing the motors to spin really fast, but only for a fraction of a
second each time, with a minute pause in between.

At this point, the 1st three tasks are done:

- [x] A PID controller for turning. 

- [x]  The millisec pauses help solve the motion blur problem while turning. 

- [x] We will still have to test blur when driving forward. We might
need to use the same "duty cycle" idea there too. 


# Stage 2

Now we need to code up both centering the person's face and driving up to them.
First, we need to figure out the sequencing. Here are a few examples. 

1. Detect a face, center the face, then drive forward some distance and assume it stays centered (two completely unrelated motion sequences)
2. Detect a face, center the face, then drive forward making sure we keep the
   face centered (hopefully just small corrections needed)
3. Detect a face anywhere in the image, then drive forward and center it simulatenously?

And what does it mean to "drive up to the person?"

1. Go forward a fixed distance for everyone? This is what is coded in Lesson 12
2. Go forward until the face is at a certain place on the image (like the
 top 1/4 of the image frame)?
3. Something else

In my mind, I'm imagining a face that is detected near the bottom left corner of the image. We ultimately want that face to end up somewhere near the top and centered horizontally, like this schematic
![Schematic of moving the face bounding box](images/schematic.png)
We can take many different paths:
* the dashed line shows us center the face then move closer, so that the person's face moves up to the top of the image.
* the solid curved line shows us accomplishing both tasks at once.

The code in Stage 1 is already set up to do the first part of
this. Turn a bit, drive forward a bit, pause, then repeat. We could
easily define a "vertical accpetance zone" as the band above image
center, and set `forward_speed=0` when the top of the bounding box
reaches that zone. But I don't like this, because what happens if the
robot overshoots or the person moves? The robot has no way to
intelligently fix its situation. But a PID controller for distance
would know to move the robot backward in that situation.

So honestly I'd rather code up the curved path right away. We can run
two PID controllers, one for the yaw angle to center the face, and
another for the forward motion to put the top of the bounding box in
an acceptable zone. Then we pass the output of each PID controller
into `drivetrain.drive(forward_motion,yaw_angle)`.  To accomplish
this, either we substantially rewrite `FollowObject` and
`AimToDirection`, or we introduce a new command.  In essence, we're
still trying to follow any object by its bounding box, but I don't
want to mess with how FollowObject is used in autonomous commands in
Lesson12, in case you want to play with those. So I'm going to call
this new command **"ApproachBBox"**. 

What constants do we need? Now worrying about the exact names, we need:

* maximum angular speed for turning
* maximum linear speed for approaching
* P (and maybe I,D) for turning
* P (and maybe I,D) for approaching. 
* the two acceptance zones for the bounding box:
  - the zone into which we must turn so the center of the bounding box is centered horizontally
  - the zone into which we must place the top of the bounding box so we are
  close enough. 
* A duty cycle for how often to pause the turn or approach

We already have a number of these defined so we just need to do the
right bookkeeping.

For the "vertical acceptance zone," ,y camera has a vertical field of
view (FOV) of 46 degrees, so measurements on the image will run from
-23 degrees to +23 degrees. Note that this is not 23 deg above/below
horizontal, but above the middle of the image. "Pitch" is the angle of
the camera above horionztal, so we can't use "pitch" here. I think I'm
going to use the greek letter "phi", as the angle above/below the
middle of the image frame. Quite randomly, I've decied that this
exclusion zone will be 4 degrees thick, and I want the top of the zone
to be at least 6 degrees away from the top of the image. So the zone
will run from 6-10 degrees away from the top of the image, or 13-17
degrees above the middle. My constants will be `APPROACH_PHI_RAD =
np.radians(15)` and `APPROACH_PHI_TOLERANCE_RAD = np.radians(2)`.

### The `ApproachBox()` Command

Writing ApproachBox() was deceptively simple as an ordinary `commands2.Command`.  In the `__init__`, create a separate PID controller for yaw and for
driving toward the person. I had no idea what `kP` to use for driving so I
set it to 1 and got pretty lucky. Then we need the four required functions:
* `initialize` resets the PID controls and sets their Setpoints
* `execute` finds the PID output and sends it into `drivetrain.drive()`
* `end` just stops the drivetrain
* `isFinished` just returns False, because we're going to run this until
the user lets go of Button B.

Some nuances in `execute`: Periodic updates about 50 times a second but
the camera only does 10-30 frames per sec, so sometimes the command will
receive the same image more than once. So it needs to know to ignore
getting the same image number multiple times. But if the timestamp on
the image gets too old, the camera might have stopped working and we should
stop the drive. Also, when the setpoints for both yaw and phi are reached,
a boolean attribute should go positive so that `robotcontainer` can do
an action, like wag the tail. 


# Stage 3

Now we need to code up the actual full drive sequence:

- [ ] Turn until it finds a face
- [ ] Drive to it the face and do some action (e.g. wag the tail for now)
- [ ] Back up, start turning again.

I want the robot to back up back to approximately where it started. We
can accomplish this by using the robot's odometry. Before it starts
moving at all toward a face, we can save its pose as `start_pose =
self.drivetrain.getPose()` and then when we're ready for it to go back,
it can determine where it is right now by `relative_pose =
drivetrain.getPose().relativeTo(start_pose)`. Then we use that
Delta-x and Delta-y to issue commands to go back to where it
started. For this, we can use the built in
`LTVUnicycleController` in WPILib to figure out how to get us from
point A to point B automatically.

# Stage 4

Now we need to introduce a 2nd object detector for facial expressions, and tie
the tail wag to them smiling (or looking "happy")
