# Lesson 12: Vision for Object Following on the XRP

You can print April Tags from [this link](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-apriltag-images-user-guide.pdf).

# Part 1: Object detection and following

Watch and follow along with Part 1 of Dr. Gene Panov's lessons on XRP
vision at https://www.youtube.com/watch?v=RItXN6ept6Q. No need to
download the code he mentions, as it is already in this
folder. Although we made the drivebase a lot more fancy in lessons
6-10, we are going to use his drivebase for these lessons.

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
at https://www.youtube.com/watch?v=z2iyzgHK9MM. This time he is going
to talk you through making the robot hit an April Tag on purpose.

You'll find the finished version of that code in `stage2/`

## Part 3: Writing Your Own Autonomous Commands

Now Watch and follow along with Part 3 of Dar. Panov's lessons on
XRP vision at https://www.youtube.com/watch?v=66HoS6A4OZc. This time you
will write some of your own autonomous commands.

## Now What?

Do something new and amaze your mentor with it.

## Advanced usage: What else can the robot look for?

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
