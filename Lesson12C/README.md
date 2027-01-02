# Lesson 12: Vision for Object Following on the XRP

You can print April Tags from [this link](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-apriltag-images-user-guide.pdf).

# Part 1: Object detection and following

Watch and follow along with Part 1 of Dr. Gene Panov's lessons on XRP
vision at https://www.youtube.com/watch?v=RItXN6ept6Q. The code here
adapts his camera, object-following, and drivetrain code from the
[`esp32_camera` branch of `xrp2cmd`](https://github.com/epanov1602/xrp2cmd/tree/esp32_camera).

Dr. Panov uses a VERY wide camera lens, and my camera's is much
narrower (60 deg), so we have to reduce his ANGLE_TOLERANCE from 50
degrees down to more like 15. You'll see this in
`commands/followobject.py`.

In teleop, use the **left stick** to drive into position. Hold **B**
(or "A" if you are using a Logitech 310) to test vision following on
its own, then release it to get manual control back. That lets you
check the camera before using it in autonomous.

In the video and the code `commands/followobject.py` you will find the
changes needed to (theoretically) allow you to use a limelight camera
or photon vision with your XRP to do the same task. Neat, huh?

### One change from the video: finding faces

Install the dependencies with `python -m pip install -r requirements.txt`.
This lesson uses **OpenCV 5 or later**. Dr. Panov's video loads a Haar
cascade with `cv2.CascadeClassifier()`. The standard OpenCV 5 package no
longer includes that detector, so we use **YuNet** through
`cv2.FaceDetectorYN` instead.

In `robotcontainer.py`, `FaceDetectorYN.create()` loads the included
`resources/face_detection_yunet_2023mar.onnx`. That's the model file: it
contains what YuNet learned about spotting faces. You don't need to train
it. The empty string means the ONNX model doesn't need a separate
configuration file. `(320, 320)` is a starting size; the helper tells
YuNet the actual frame width and height before detecting.
We use a score threshold of `0.8`: YuNet ignores guesses it scores below
that number. If it's missing faces or seeing faces in the furniture,
try changing the threshold and compare what happens.

You can still follow the video for what happens **after** the camera
finds a face. The helper gives the robot the same four numbers:
`(x, y, width, height)` in pixels, with `x` and `y` locating the box's
top-left corner. To the drivetrain, a box is a box.

`python -m robotpy sim --xrp` opens the simulator and a separate
**robot camera 1** window. The box in that window is the one the robot is
using to follow the target. `robot.py` launches `preview.py` as a second
Python process so OpenCV can open its window on its own main thread, as
macOS requires. The robot reads the ESP32 stream once and sends the
already-annotated frames to the viewer through a local pipe.

Press **Q** or **Esc** in the camera window to close it without stopping
detection. When RobotPy exits, it closes the viewer too. To run with the
camera but without a preview, set `XRP3_NO_PREVIEW=1` in your environment.
The window needs a desktop and an OpenCV build with GUI support.

If the camera doesn't connect, join the ESP32's Wi-Fi and try
`http://192.168.42.21:81/stream` in your browser. Close the browser stream
again before running RobotPy so the ESP32 can serve the robot's connection.
The ESP32 serves a sequence of JPEG images over
HTTP (called **MJPEG**). The lesson opens that stream with OpenCV's
`VideoCapture`. If it works in the browser but not in Python, check that
your OpenCV build has an FFmpeg video backend.
In the simulator's **Joysticks** panel, assign your controller to port 0
and check that pressing a button changes its display. On a Logitech F310,
try the **X** setting on the back switch for Xbox-style mappings. Unplug
and reconnect it after changing modes, then check its port assignment
again because it can show up as a different device. This lesson silences
repeated joystick warnings in simulation so they don't bury camera errors.

## There is a huge bug in the code!!

Have the robot look at your face many degrees off center. Hold down
the "B" button for a long time. The robot takes lots of little steps
to turn, and instead of stopping when your face is centered, it just
keeps going until you let go of "B". If you hold down "B" again, it
reverses direction but still keeps going when your face is centered.

If you have a command-line terminal open and launched the code using
`python -m robotpy sim --xrp`, then there should be hundreds of lines
of output that look like this:
```
AimToDirection: -3.1774062499999993 degrees remaining, -0.15 turn speed
AimToDirection: -3.1773860099757147 degrees remaining, -0.15 turn speed
AimToDirection: -3.1773860099757147 degrees remaining, -0.15 turn speed
AimToDirection: -3.1773860099757147 degrees remaining, -0.15 turn speed
```
Do you see how the angle is barely changing? But if watch where your
face is in the image, it is moving a degree or two each time the robot
turns.

### **This is a critical lesson in debugging.**

Take a few minutes to think about what might be happening here. Because
it is one of the most common errors I see in robot coding...

Got an idea? OK, read on.

There are three units of angles that we are always using, which means we're
also guaranteed to screw them up.
* Rotations, from 0 to 1
* Radians, from 0 to 2*pi
* Degrees, from 0 to 360. 

In `commands/aimtodirectionpy`, the `execute()` function of
`AimToDirection` assumes everything is in degrees. The variable names
explicitly say so.  Now let's go to the file `subsystems/drivetrain.py`.
The robot's position and velocity are measured by its gyro. A quick look
in the WPILib libraries tells me that 
`GetGyroAngleZ() returns a value in **radians**. It also returns `GetGyroVelocityZ()` in **radians per sec**.  There is a small bit of code in `drivetrain.py`:
```
        # Set up the differential drive controller and differential drive odometry 
        self.odometry = DifferentialDriveOdometry(
            Rotation2d.fromDegrees(self.getGyroAngleZ()), self.getLeftDistanceInch(), self.getRightDistanceInch())
```
There's the start of the bug. The user who wrote this code computes
a rotation from degrees, but the values being provided are in radians.
That means that when the robot wants to know where it is pointed from
its gyro, its own angle will always be 57.3 times too small (because
one radian is 57.3 degrees). Whenever you ask for a rotation and the
robot turns WAAAAY too slow or WAAAAY to fast, check if you are
mixing units. 

Let's fix this error. I've done it in the `stage1` directory.

Everywhere in `subsystems/drivetrain.py` that you see
`Rotation2d.fromDegrees(self.getGyroAngleZ()) `, you need to replace
it with `self.gyro.getRotation2d()`.  This is an object, not a number,
so if we want it in degs, we will say `heading.degrees()`, and if we
want radians, `heading.radians()`. That way we control our units.

We should probably annotate all the `getGyroAngle` and `getGyroVelocity`
functions to tell future users that the output is in rads, not degs.

Are our angles correct now in `commands.aimtodirection.py`?
```
        currentDirection = self.drivetrain.getHeading()
        rotationRemaining = self.targetDirection - currentDirection
        degreesRemaining = rotationRemaining.degrees()
```
`currentDirection` is a `Rotation2d` object so it knows its own units. `self.targetDirection` is a `Rotation2d` object so it knows its own units. The subtraction of the two is a new `Rotation2d` object, and we convert that to degrees explicitly on the 3rd line. So yes, `degreesRemaining` is good.

We aren't done, though. We also have
```
            turnVelocity = self.drivetrain.getGyroVelocityZ()
            if abs(turnVelocity) < AimToDirectionConstants.kAngleVelocityToleranceDegreesPerSec:
                print(f"AimToDirection: finished with velocity {turnVelocity}")
                return True
```
We know that `getGyroVelocityZ()` is in radians but our tolerance constant is in deg/sec. We could redefine the constant in radians, or convert `turnVelocity` to degrees. Your choice. I vote for the 2nd option. Add `import math` to
the top of the file, and then use math.degrees() to convert rads to degs when you define turnVelocity above. Honestly, you could also just multiply by 57.3
and be done with it. 

# Part 2: Autonomously Hitting Targets

Watch and follow along with Part 2 of Dr. Panov's lessons on XRP vision
at https://www.youtube.com/watch?v=z2iyzgHK9MM. The video links to his
[`xrp3cmd` repository](https://github.com/epanov1602/xrp3cmd). Try writing
the find, follow, and final drive sequence yourself before checking the
finished code in `stage2/`.

The reference uses two printed `tag36h11` AprilTags, IDs **1** and **2**.
Run `python -m robotpy sim --xrp` from `stage2/` and first hold **B** in
teleop to check that the robot turns toward a tag. Then select
**Autonomous** in the simulator. It finds tag 1, follows it until the tag
is large enough and lined up, and drives the last 10 inches. It then
does the same for tag 2. If a tag is missing or lost before the robot
gets close, the routine stops instead of driving the last 10 inches.
If your tag size or camera differs, check the `maxSize=26` cutoff in
`stage2/robotcontainer.py`; it’s an apparent angle in degrees, not a distance.

## Part 3: Writing Your Own Autonomous Commands

Now watch and follow along with Part 3 of Dr. Panov's lessons on
XRP vision at https://www.youtube.com/watch?v=66HoS6A4OZc. This time you
will write some of your own autonomous commands.

## Now What?

Do something new and amaze your mentor with it.

# Advanced usage

## What else can the robot look for?

A **detector** finds something in an image. A **tracker** tries to keep
following a box once a detector has found it. The lesson's `TrackerVit`
does the second job; it doesn't decide whether the box contains a face,
a ball, or your extremely suspicious orange sock.

| What to look for | Detector | What you need |
|---|---|---|
| A face | YuNet, through `cv2.FaceDetectorYN` | The [OpenCV Zoo model](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) included here. It finds faces; it doesn't identify people. |
| A printed AprilTag | `pupil_apriltags.Detector` | The `pupil-apriltags` package and a printed `tag36h11` tag. You can filter by tag ID. |
| An orange tennis ball | OpenCV color filtering and contour detection | No model download. The helper looks for orange pixels and checks the shapes they form. Lighting and other orange objects can fool it. |
| A person, dog, or sports ball | A general object detector such as YOLO | The optional example uses `ultralytics` and separate model weights. A pretrained COCO model recognizes the categories it was trained on, not every FRC game piece. |

To try another lesson option, look for the `CVCamera(...)` call in
`robotcontainer.py`. Change `detector=face_detector` to
`detector=apriltag_detector` or `detector=tennis_ball_detector`. The name
without `()` hands the camera a function to call when a frame arrives.
Each helper returns the same kind of box, so the following command
doesn't need to know which detector produced it.

For the older Haar XML examples, standard OpenCV 5 doesn't bundle the
cascades or expose `cv2.CascadeClassifier()`. Use a separate environment
with OpenCV 4 if you want to follow that part of the video exactly. YuNet
is a face detector; swapping its ONNX file for an old eye or full-body
XML file won't turn it into a different detector.

## Alternative code designs that use Commands

The `FollowObject` command is a great example of using other commands,
like `AimToDirection` and `DriveDistance`. If you look inside
`commands/followobject.py`, you'll see that there is a particular
problem being solved: look at a fresh frame, choose one move, finish
that move, and look again.  It accomplishes this by making its own
subcommand every cycle, but that also means a lot of bookkeeping to
initialize(), execute(), isFinished(), and end() each cycle. That
might be more bookkeeping than a long task generally needs.

A totally different approach that uses the Commands framework would be
a sequence that stores the current frame number, waits until a new
frame comes in, and then selects what to do based on that new frame:

```
one_step = cmd.sequence(
    cmd.runOnce(remember_current_frame),
    cmd.waitUntil(has_newer_frame),
    SelectCommand(choose_move_from_camera, chooser_function),
)

follow = one_step.repeatedly().until(should_i_stop_following)
```

You could implement it like this:
```
from commands2 import SelectCommand, SequentialCommandGroup, cmd
from wpimath.geometry import Rotation2d

from commands.aimtodirection import AimToDirection


class FollowObject(SequentialCommandGroup):
    ANGLE_TOLERANCE = 15
    def __init__(self, camera, drivetrain, stop_requested):
        self.camera = camera
        self.drivetrain = drivetrain
        self.frame_before_move = 0
        self.target_heading_deg = 0.0

        turn = AimToDirection(self.target_heading, drivetrain)
        advance = AimToDirection(
            self.target_heading, drivetrain, fwd_speed=1.0
        ).withTimeout(0.5)

        one_step = cmd.sequence(
            cmd.runOnce(self.remember_current_frame),
            cmd.waitUntil(self.has_newer_frame),
            SelectCommand(
                {"turn": turn, "advance": advance, "wait": cmd.none()},
                self.choose_move,
            ),
        )

        follow = one_step.repeatedly().until(stop_requested)
        super().__init__(follow.finallyDo(lambda _: drivetrain.stop()))

    def remember_current_frame(self):
        self.drivetrain.stop()
        _, self.frame_before_move, _, _ = self.camera.get_detected_object()

    def has_newer_frame(self):
        _, frame, _, _ = self.camera.get_detected_object()
        return frame > self.frame_before_move

    def choose_move(self):
        _, _, (yaw_deg, _), _ = self.camera.get_detected_object()
        if yaw_deg is None: # nothing found
            return "wait"

        # Image yaw is positive to the right; robot heading is positive to the left.
        heading = self.drivetrain.getHeading() + Rotation2d.fromDegrees(-yaw_deg)
        self.target_heading_deg = heading.degrees()
        return "advance" if abs(yaw_deg) < self.ANGLE_TOLERANCE else "turn"

    def target_heading(self):
        return self.target_heading_deg
```
vand to actually use this, we have to update `robotcontainer.py` to request
a stop when button B is released.
```
b_button = self.gamepad.b()
follow = FollowObject(
    self.camera,
    self.drivetrain,
    stop_requested=lambda: not b_button.getAsBoolean(),
)
b_button.onTrue(follow)
```
Is all this necessarily better than what Dr. Panov wrote? Nope. Like I said,
he was solving a particular need and there are dozens of ways to do that.
However, this new option will be useful if we want to add more
constraints, like when to stop moving forward depending on where
a face is in the image. That is for Lesson 13!
