# Lessons for using the XRP robot.

These lessons are based on the amazing video tutorials and
repositories of Dr. Gene Panov, who is a mentor on FRC Team 714. Huge
thanks to him for discovering the XRP, posting the videos, and making
the code public. You can find his base codes here at https://github.com/epanov1602. He deserves all the credit for inspiring this library.

## First Step: Learn Python

If you've never coded in python before, or just need a refresher, I
strongly recommend https://cscircles.cemc.uwaterloo.ca/. You can do
the text-based lessons really quickly and make a free account to keep
your progress. They also have a video-based lesson plan if you prefer
that. There are dozens of other places to learn, like code academy,
code warriors, py4e, but I really like this website because it is run
by a university, straightforward, fast, and not infantalizing.  If you
create an account on cscircles, go to your profile, scroll down a ways
and find "Guru's Username." If you want, I can give you my username
on cscircles and you can send me questions directly through
that system. 


## Next Step: Build the robot

* Follow this video to build it:
  https://www.youtube.com/watch?v=D6m1FcjIfis. **Note** There are 3
  tiny screws in the kit--two of them are to attach the wheels to the
  motors, and you will need these even though the guy in the video
  says you won't.

* Follow this video to test it using WPI's XRP website:
  https://www.youtube.com/watch?v=idhONRByaBM. **Note** We are going
  to use WPILib moving forward, so you are only going to use this
  website to perform all the initial tests.

* You are going to need a joystick. The best ones to use are an XBox,
PS4, or PS5 controller. The FIRST software has libraries defined for
each of those, called `XboxController`, `PS4Controller`, and
`PS5Controller`.  I bought a Logitech F310, which can work with
`XboxController` as long as you flip the little switch in the back to
"D" and press the "mode" button on the front so the green LED light
turns off. All the lessons below assume you have an Xbox
Controller. If you are using the PS4 or PS5 controller, just find
"XboxController" in the `robot.py` or `robotcontainer.py` file and
change it.

## First Lessons: Software and Frameworks

* Lesson 01
   - Gene Panov's first video, introduction to XRP robot and very basic drive.
   - You set up python, pycharm, connect to the robot, and push code. 
   - You add deadband and a very simple virtual bumper. 
* Lesson 02
   - Reorganizing the code using `commands` framework.
* Lesson 03
   - Reorganizing the code using `magicbot` framework.

### From this point forward, anything ending in "C" uses the `commands` framework, and "M" uses `magicbot`

* Lesson 04 ([Commands](Lesson04C/) · [MagicBot](Lesson04M/))
   - Gene Panov's 2nd video
   - You bind buttons to commands and program many different actions
* Lesson 05 ([Commands](Lesson05C/) · [MagicBot](Lesson05M/))
   - Gene Panov's 3rd video
   - A lot about on proportional controls and making sequences
* Lesson 06
   - Why is any of this useful for an actual FRC robot?
   - The differences between `Commands` and `MagicBot` framework

### What is Feedforward and PID: An intuitive exploration:
* Lesson 07 ([Commands](Lesson07C/) · [MagicBot](Lesson07M/))
   - Start with static friction, then use WPILib feedforward to predict the voltage needed for a wheel speed.
* Lesson 08 ([Commands](Lesson08C/) · [MagicBot](Lesson08M/))
   - Use WPILib PID feedback to slow down near an obstacle and back away if it gets too close.
* Lesson 09 ([Commands](Lesson09C/) · [MagicBot](Lesson09M/))
   - Combine feedforward and PID in a shared teleop and autonomous wheel-speed loop, using the same architecture as a full-size FRC robot.
* Lesson 10 ([Commands](Lesson10C/) · [MagicBot](Lesson10M/))
   - Use the virtual bumper to trigger a one-shot servo tail wag after the robot backs away and settles.

## Vision

* Lesson 11
   - Adding an ESP32S3 camera to the robot
* Lesson 12 ([Commands](Lesson12C/) )
   - Dr. Gene Panov's videos on vision
   - Three instructional videos on using the camera
   - Detect and drive toward objects
   - Hit objects autonomously
   - Create your own autonomous commands.

* Lesson 13 ([Commands](Lesson13C/))
   - Four stages to make a multi-sequenced vision autonomy demo that turns in place until it sees a face, drives up to the person, waits for a thumbs up or down gesture, reacts with the tail, then drives back to the starting point and looks for another face. 
   - Stage 1: Centers a face in the camera image, drives toward it with PID, and wags the tail when it reaches the target.
   - Stage 2: Turns to find a face, approaches it, wags, then backs up and repeats while you hold X.
   - Stage 3: Adds a separate Y-button test that uses MediaPipe to detect a thumbs-up gesture and trigger a wag.
   - Stage 4: Adds gestures to the greeting loop: wag for thumbs-up, lower the tail for thumbs-down, or skip the reaction if there's no gesture, then back up.

---

# The complete "FRC Python from Absolute Zero" playlist from Dr. Panov:

**1.** How We Started: https://www.youtube.com/watch?v=gauDdVtz1wQ

**2.** Small safe Robot - XRP: https://www.youtube.com/watch?v=doHw68EDf84 (this is Lesson 01)

**3.** Command Based Small XRP: https://www.youtube.com/watch?v=IMcCfoPA8P4 (this is Lesson 04)

**3P.** Proportional Control Is Everywhere (Lesson 05):
[Gene Panov’s upload](https://www.youtube.com/watch?v=ckXZJz5kH6A) ·
[Team 714’s upload](https://www.youtube.com/watch?v=iWZxhCIgLWY)

**3V.** Vision for object-following robot: https://www.youtube.com/watch?v=RItXN6ept6Q (the video he mentions of his 
student explaining the camera is at https://www.youtube.com/watch?v=YXhtoQTlq6U&t). This is one part of Lesson 12.

**3T.** Autonomously hitting ostacles using camera: https://www.youtube.com/watch?v=z2iyzgHK9MM.  This is another part of Lesson 12.

**3Y.** Making your own commands: https://www.youtube.com/watch?v=66HoS6A4OZc. This is the 3rd part of Lesson 12. 

**4.** Simple Rev Tank: https://www.youtube.com/watch?v=fDLtGSMIzp0

**5.** Tank Drive with Odometry: https://www.youtube.com/watch?v=DhYMjLz0ync

**6.** Swerve Drive with Odometry: https://www.youtube.com/watch?v=44iMiQXQH5U. His associated software repo is at https://github.com/epanov1602/CommandRevSwerve. He also recommends looking at https://github.com/EWall25/swervepy


**6A.** Simple Localization with Limelight: https://www.youtube.com/watch?v=XaRrQIs9nD4

**7.** Robotic Arm: https://www.youtube.com/watch?v=LK_3x4hh1ik

**8.** Limelight Camera: https://www.youtube.com/watch?v=8b9DZQ8CyII

**9.** Intake: https://www.youtube.com/watch?v=66ylrm3AKcE

**10.** Shooter: https://www.youtube.com/watch?v=EaTflxCLpQY

**11.** First Real Command: https://www.youtube.com/watch?v=fVBM7mdL_tU

**12.** Command with timers: https://www.youtube.com/watch?v=olkrq8lZ9bs

**13.** Autonomous Driving Part A: https://www.youtube.com/watch?v=qyBeTRxfuNw

**14.** Autonomous Driving Part B: https://www.youtube.com/watch?v=Qx2SbmgZEFw

**15.** Super simple Photon vision: https://www.youtube.com/watch?v=wza2zjz49co

**16.** Dirt cheap FRC Robot localizer: https://www.youtube.com/watch?v=uepJraxo4rA
