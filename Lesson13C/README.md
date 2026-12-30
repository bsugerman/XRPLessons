# Let's made an even better doggie than Lesson 10

In Lesson 12, we added basic camera vision and were able to spin to
follow person's face. The XRP robot turns slowly, in tiny bursts,
which isn't very sophisticated. And then it doesn't do anything
else. Let's update Lessons 10 and 12 so that the robot turns to find a
person, drives a little way toward them, and when the do some sort of
gensure (a smile, a thumb's up sign), it wags its tail. Then it backs
up a bit, turns again to look for a person, and repeats. It's a great
demo for a group of people.

Think for a moment about what we will need to accomplish this...

Are you ready?

### Here is my answer:

**Stage 1**

* Write a new command to both center a person's face in the image and drive toward it
using PID controllers. We need to select a stopping criteria for driving
toward the person based on where their face is in the image.

* Pause very briefly every now and then to ensure that we get a frame
without blur.

* We'll probably need **VGA (640 x 480)** from the camera for these tests.

Note: In the [Lesson 11 camera
  sketch](../Lesson11/CameraWebServer/CameraWebServer.ino), if you are
  streaming in SVGA, you need to edit and redeploy it to make VGA the
  setting after every reset.  

**Stage 2**

* Rotate in place until it finds a person, drive up to them, then
back away. 

** Stage 3**

* Write an object detector for facial expressions, and test it.

** Stage 4**

* Put it all together so the robot doesn't was until a person makes a
  thumbs-up gesture.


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

**Objective: PID controllers for turning and moving forward**

Now we need to code up both centering the person's face and driving up to them.
First, we need to figure out the sequencing. Here are a few examples. 

1. Detect a face, center the face, then drive forward some distance and assume it stays centered (two completely unrelated motion sequences)
2. Detect a face, center the face, then drive forward making sure we keep the
   face centered (hopefully just small corrections needed)
3. Detect a face anywhere in the image, then drive forward and center it simulatenously?

And what does it mean to "drive up to the person?"

1. Go forward a fixed distance for everyone? 
2. Go forward until the face is at a certain place on the image (like the
 top 1/4 of the image frame)?
3. Something else

I think every problem deserves a picture to help solve it. 
In my mind, I'm imagining a face that is first detected near the
bottom left corner of the image. We ultimately want that face to end
up somewhere near the top and centered horizontally, like this
schematic
![Schematic of moving the face bounding box](images/schematic.png)
We can take many different paths, with two extremes being
* the dashed line shows us center the face then move closer, so that the person's face moves up to the top of the image.
* the solid curved line shows us accomplishing both tasks at once.

We already have the ability to turn toward and approach an object from
Dr. Panov, in `commands/followobject.py`: 
turn a bit, drive forward a bit, pause, then repeat. We could
define a "vertical accpetance zone" as the band above image
center, and set `forward_speed=0` when the top of the bounding box
reaches that zone. But I don't like this, because what happens if the
robot overshoots or the person moves? The robot has no way to
intelligently fix its situation. But a PID controller for distance
would know to move the robot backward in that situation.

So honestly I'd rather code up the curved path right away. We can run
two PID controllers, one for the yaw angle to center the face, and
another for the forward motion to put the top of the bounding box in
an acceptable zone. Then we pass the output of each PID controller
into `drivetrain.drive(forward_speed,yaw_speed)`.  To accomplish
this, either we substantially rewrite `FollowObject` and
`AimToDirection`, or we introduce a new command.  In essence, we're
still trying to follow any object by its bounding box, but I don't
want to mess with how FollowObject is used in autonomous commands in
Lesson12. So I'm going to write a new command **"ApproachBBox"**. 

What constants do we need? Without worrying about the exact names, we need:

* maximum angular speed for turning 
* maximum linear speed for approaching
* P (and maybe I,D) for turning
* P (and maybe I,D) for approaching. 
* the two acceptance zones for the bounding box:
  - the zone into which we must turn so the center of the bounding box is centered horizontally
  - the zone into which we must place the top of the bounding box so we are
  close enough. 

We already have a number of these defined so we just need to do the
right bookkeeping.

For the "vertical acceptance zone," my camera has a vertical field of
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

Some nuances in `execute`: `Periodic` updates about 50 times a second but
the camera only does 10-30 frames per sec, so sometimes the command will
receive the same image more than once. It needs to know to ignore
getting the same image number multiple times. But if the timestamp on
the image gets too old, the camera might have stopped working and we should
stop the drive. Also, when the setpoints for both yaw and phi are reached,
a boolean attribute should go positive so that `robotcontainer` can do
an action, like wag the tail. Finally, we need to clip the angular and
linear speeds to whatever maximum values we define in constants. 

### My code dramatically overshoots the turn.

Using the PID controller for yaw, my robot wildly overshoots trying to
point at my face. No matter how much "PID" tuning I do (including
adding `D` and `I` terms), I can never slow it down enough. I 
tried lowering the `k.MAX_OMEGA_RADPS` to an absurdly small number
below 1 deg/sec, and it didn't slow down the angular speed nor help
with this overshoot problem.  The cause is subtle but super important:

The motors we are using have to overcome a lot of static friction to
spin, and once they do spin, they spin pretty fast. Early on, we added
feedforward and the `DRIVE_kS` term to overcome static friction.
Lowering `DRIVE_kS` just means the motors whine more before they
spin. But once they start spinning, they spin pretty fast.  Lowering
`DRIVE_kP` has a minimal effect, since the proportional term is just
to control the angular velocity **once we overcome static friction.**
What do you do if the slowest spinning speed is still too fast?

One solution is to use "pulse width modulation," or a "bang bang"
controller where you turn the motor on and off rapidly. That's quite
different from what Lesson12 does, where the pause between turns is
quite long. I looked into this, and our two motors are already using
pulse-width modulation to run in the first place; I didn't feel
like editing that. So instead I've done a sneaky hack: We know that
every `periodic()` function runs about once per 20 ms. What if we let
it turn the robot for _N_ updates, then pause once?  I put a counter
into the `__init__()` `ApproachBBox`, and then I update it every time we call `execute`. Then I defined a constant `k.SEARCH_TURN_DUTY_CYCLE=8`, and every 8 updates, I pause the motor by calling `self.drivetrain.stop()`. I'm still
allowing the motors to spin really fast, but only for a fraction of a
second each time, with a teeny pause in between.


# Stage 2

Now we need to code up the actual full drive sequence:

1. Turn until it finds a face
2. Drive to it the face and do some action (e.g. wag the tail for now). 
3. Back up, start turning again.
4. Loop until some stopping criteria.

First question: should this be autonomous? For now, I'm thinking of binding
a button to it for testing and if I let go of the button, it stops.

Second question: how do we chain these all together into a loop? I'm going to try a `SequentialCommandGroup`.

Third question: do we have all the commands needed? #1 can use
FindObject(). #2 can use ApproachBBox() and threeWags(). And #3 can
use `DriveTrajectory()`. So yes, we have everthing we need.
We can made the command sequenece loop in
`RobotContainer.py` by adding `.repeatedly()` to the `whileTrue`.

How does the `SequentialCommandGroup` work? In the class `__init__`, you
define every command you are going to use, and then give them in the proper
order in the `super().__init__(<list out your commands sequentially>)`.

But there is an important nuance here. To use the `DriveTrajectory()` command,
we need to know the endpoint, i.e. where the robot should drive back to.
That is where the robot was right after it detected a face but before
it started to drive there with `ApproachBBox`. When you define this
`SayHiLoop()` at the initialization of RobotContainer, you have no idea
where the robot will be when you push the button to start this sequence.
And after one loop is done, that endpoint 
it will probably have changed. So we need a way to measure it during
the sequence, and pass that value to `DriveTrajectory()` dynamically.

Here is how I did it:
```
class SayHiLoop(SequentialCommandGroup):
    def __init__(self, camera, drivetrain, arm):
        self.start_pose = None
        self.drivetrain = drivetrain

        find_face = FindObject(
            camera, drivetrain,
            step_degrees=k.FINDOBJECT_STEP_DEG,
            pause_seconds=k.FINDOBJECT_PAUSE_SEC,
        )
        approach = ApproachBBox(camera, drivetrain)
        return_to_start = DeferredCommand(
            lambda: DriveTrajectory(drivetrain, endpoint=self.start_pose),
            drivetrain,
        )

        super().__init__(
            find_face,
            cmd.runOnce(self.save_start_pose),
            approach.until(lambda: approach.arrived),
            threeWags(arm),
            return_to_start,
        )

    def save_start_pose(self):
        self.start_pose = self.drivetrain.getPose()
```

Why do we need to wrap `DriveTrajectory` in both a `lambda` and a
`DeferredCommand`?

When this command is set up in `RobotContainer`,
`self.save_start_pose()` runs later, after `FindObject` finishes. If I
constructed `DriveTrajectory(drivetrain, endpoint=self.start_pose)` up
front, it would store an endpoint of None. Assigning a pose to
`self.start_pose` later won't update the endpoint it already stored.

`DeferredCommand` waits until that actual step starts, then creates `DriveTrajectory` with the pose saved in `self.start_pose`. The `lambda` is needed to
actually put the current value of `self.start_pose` into the definition of
`DriveTrajectory`.

If this were an autonomous command and I always wanted to robot to
come right back to where it started, then this DeferedCommand wouldn't
be necessary. Also, this isn't the only way to solve this problem. We
could just as easily change DriveTrajectory to accept a function that
supplies the endpoint, like AimToDirection does. But I thought this
was a good lesson for using the advanced command feature.


# Stage 3

Now we need to introduce a 2nd object detector for facial expressions
or physical gentures, and tie the tail wag to that detection. Facial
expressions can make for a fun demo (wag if the person smiles,
drop the tail like a sad dog if the person makes a sad face). But I think
physical gestures like a thumb's up or a flat palm can be great ways
for a human to interact with a robot when picking up an item from a human
player, or maybe during an autonomy sequence (if video feedback is allowed).

I found the python library MediaPipe, which has a `GestureRecognizer`
task.  I'm not sure if we could use this on an actual FRC robot but
since XRP runs off our laptops, there's more than enough computer
power for this exercise, and the code is very robust.  You can learn
about at
[https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer]. That
page has a quick start guide and API. To start, we just need to
install it: ``` pip install mediapipe ```

You also need to download gensture_recognizer.task (8 Mb) into the `resources/`
directory:
```
curl -L -f -o "resources/gesture_recognizer.task" "https://huggingface.co/litert-community/MediaPipe-GestureRecognizer/resolve/main/gesture_recognizer.task"
```

Stage 2 has the XRP robot wag its tail as soon as the face reaches the
right spot in the image. For this stage, we are going to need to create
a new command `WatchGesture()`, which will be called repeatedly once
the `ApproachBBox.arrived==True`. `WatchGesture()` will look for specific
gestures and then populate an attribute `gesture` such that
`gesture=False` by default or if the detection is `None` or `Unknown`,
otherwise it will return the detected gesture string, which can be

```
ID	Category Label 	Gesture
	Unknown / None	Unrecognized hand pose
1	Closed_Fist	Closed fist
2	Open_Palm	Open palm
3	Pointing_Up	Index finger pointing up
4	Thumb_Down	Thumb pointing down
5	Thumb_Up	Thumb pointing up
6	Victory	        Peace / victory sign
7	ILoveYou	ASL "I Love You" sign
```

The URL for gesture_recognizer has base code to start with. I downloaded
a few jpg images of people with different hand gestures and tested it out.
The `result` is a dictionary of four outputs, including `result.gesture`.
You should look at how it is stuctured.

Now I made a new command that grabs `self.camera.frame` from the camera,
and runs that through the same recognizer. Note that OpenCV saves images
in Blue-Green-Red format but MediaPipe wants Red-Blue-Green color order,
so we have to swap them using `cv2.cvtColor`. Then we have to figure out
if any gestures we care about are in the results, and if they are, set
an attribute like we did to indicate that ApproachBBox was finished. I also
included logic to tell if the camera went stale, or to give up if the
person did not make a hand gesture within 8 seconds.

To test this, I bound the `WatchGesture()` command to button Y in
`robotContainer` so I could test it out myself. This used some of the
command logic from many lessons back:
```
        watcher = WatchGesture(self.camera, ['Thumb_Up'])
        (teleop & self.gamepad.y()).onTrue(
            watcher.andThen(
                cmd.either(
                    threeWags(self.arm),
                    cmd.none(),
                    lambda: watcher.finished)
                )
            )
```

Note: I get these warnings each time the detector is initiated:
```
I0000 00:00:1798669441.587870 3307076 gl_context.cc:369] GL version: 2.1 (2.1 INTEL-20.7.3), renderer: Intel(R) Iris(TM) Plus Graphics 640
W0000 00:00:1798669441.588571 3307076 gesture_recognizer_graph.cc:129] Hand Gesture Recognizer contains CPU only ops. Sets HandGestureRecognizerGraph acceleration to Xnnpack.
I0000 00:00:1798669441.590329 3307076 hand_gesture_recognizer_graph.cc:250] Custom gesture classifier is not defined.
W0000 00:00:1798669441.622076 3310883 inference_feedback_manager.cc:114] Feedback manager requires a model with a single signature inference. Disabling support for feedback tensors.
W0000 00:00:1798669441.650662 3310883 inference_feedback_manager.cc:114] Feedback manager requires a model with a single signature inference. Disabling support for feedback tensors.
W0000 00:00:1798669441.652197 3310883 inference_feedback_manager.cc:114] Feedback manager requires a model with a single signature inference. Disabling support for feedback tensors.
W0000 00:00:1798669441.652337 3310883 inference_feedback_manager.cc:114] Feedback manager requires a model with a single signature inference. Disabling support for feedback tensors.
```
They're very annoying but you can annoy them. 

# Stage 4

Now change the sayhiloop.py to call the WatchGesture() function and react
depending on its `finished` attribute. Done!