# Lesson 05C: Introduction to Proportional Controls

Put a strip of tape on the floor and walk toward it. Now try to land your
toes on the tape **without shortening your steps**. You'll probably land
just short or stomp right over it. In Lesson 04 our XRP did something
similar: it used the same motor effort right up to the goal, then we told
it to stop. The wheels didn't get the memo instantly.

This time we'll teach the robot to hurry when it's far away and ease off
as it gets close. Then we'll time it around a square. If the robot takes
a scenic detour, the stopwatch is going to notice.

This lesson follows Dr. Gene Panov’s
[*Proportional Control Is Everywhere!* video](https://www.youtube.com/watch?v=ckXZJz5kH6A)
and adapts the Commands2 code from his [`xrp2cmd` repository](https://github.com/epanov1602/xrp2cmd).
If you get stuck, check the finished code in `answers/`.

In the video, Dr. Panov calls the gamepad `j0`, short for “joystick
zero.” Here it’s called `self.gamepad` and still uses Driver Station port 0.
