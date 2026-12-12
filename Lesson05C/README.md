# Lesson 05C: Introduction to Proportional Controls

Put a strip of tape on the floor and walk toward it. Now try to land your
toes on the tape **without shortening your steps**. You'll probably land
just short or stomp right over it. In Lesson 04 our XRP did something
similar: it used the same motor effort right up to the goal, then we told
it to stop. The wheels didn't get the memo instantly.

This time we'll teach the robot to hurry when it's far away and ease off
as it gets close. Then we'll time it around a square. If the robot takes
a scenic detour, the stopwatch is going to notice.

This is straight out of Gene Panov's lessons. Please watch the
video at https://www.youtube.com/watch?v=ckXZJz5kH6A and complete
the coding in this directory. If you get stuck, the completed
code is in the `answers/` directory.

In the video, Dr. Panov calls the controller `j0`, short for “joystick
zero.” I call it `self.controller` here so you can tell what it is at a
glance. It still uses Driver Station port 0.
