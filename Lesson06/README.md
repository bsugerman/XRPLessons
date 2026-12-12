# Lesson 06: Why is any of this useful for an actual FRC robot?

I’m about to date myself: have you heard “wax on, wax off”? In *The
Karate Kid*, Mr. Miyagi has Daniel wax cars. Daniel thinks he’s doing
chores. Then he finds out the same motions can block a punch. You don’t
need to have seen the movie. The point is that he already knows the
motion by the time he finds out what it’s for.

That’s what the XRP has been doing for us. Suppose you need the 
full-size FRC robot to drive to a scoring spot, line up, and raise an
arm. Where do you even start? Let’s look at what you already know.

## Your XRP skills, on a bigger robot

| What you practiced | Where it shows up on an FRC robot |
|---|---|
| [Lesson 01](../Lesson01/): Read a joystick, ignore tiny readings near center with a **deadband**, use a distance sensor to limit forward motion, and move an arm with a button. | A full-size machine can creep from a noisy stick, too. An intake can use the same kind of “if the sensor sees a game piece, stop the rollers” rule as your virtual bumper. The sensor and motor can change; the decision is still an `if`. |
| [Lesson 02](../Lesson02/): Put hardware in subsystems, put actions in commands, and let the scheduler handle who gets control. | Your driver and an automatic lineup command may both want to steer. You’ve already seen how an action can take over the drivetrain and give it back when it finishes. The same layout lets someone work on the arm without editing the driving code. |
| [Lesson 03](../Lesson03/): Build the same behavior with MagicBot components. Each loop, other code asks for a move and the component applies it. | Keeping the request separate from the motor details means your autonomous routine can ask the drivetrain to move without knowing what’s plugged in where. The component also has a clear place to decide what to do when requests stop. |
| [Lesson 04C](../Lesson04C/) / [04M](../Lesson04M/): Use encoders to measure travel and a gyro to measure turns. Chain moves into a square with commands or states. | “Drive to the scoring area, turn, then raise the arm” is another sequence of small jobs. Give each job a way to tell when it’s done. A timeout gives it a way to give up if it gets stuck. |
| [Lesson 05C](../Lesson05C/) / [05M](../Lesson05M/): Compare the goal with the measurement, correct more when you’re far off, and ease up as you get close. Use **odometry** (an estimate of where the robot is and which way it faces) to drive to points on a map. | The same questions come up when lining up to score: “Where am I? How far off am I? How hard should I correct?” The dashboard helps you see whether the robot’s answers match what you see on the field. |

## What changes when you meet the big robot?

Look at its drivetrain first. The XRP steers by turning its left and
right wheels at different speeds. A **swerve** drive can point each wheel
in its own direction, so it can also slide sideways. There’s more math
between “go that way” and “move these motors,” but the loop is familiar:
read the inputs, ask for motion, measure what happened, and adjust.

You might also meet a **SPARK MAX**, a box that controls a motor. If it’s
connected over **CAN** (a network the controllers share), a **CAN ID** lets
your code address a particular controller. Think of it as a mailbox
number. You need to get the number right, but it doesn’t tell you when
the arm is high enough or how to stop the robot at the right spot.

You’ll look up the new hardware calls, check which direction counts as
positive, and tune the numbers on the actual robot. Your XRP’s motor
effort settings won’t carry over. Knowing how to check that an encoder
counts the right way, or how to tell whether a move stopped because it
reached its goal or ran out of time? That carries over immediately.

## What we’ll build next

- [Lesson 07C](../Lesson07C/) / [07M](../Lesson07M/): **Feedforward** —
  predict how much voltage the motor will need, starting with what it
  takes to get the wheels moving.
- [Lesson 08C](../Lesson08C/) / [08M](../Lesson08M/): **PID feedback** —
  build on the proportional correction you tried in Lesson 05. Use a
  distance reading to ease up near a wall and back away if it gets too close.
- [Lesson 09C](../Lesson09C/) / [09M](../Lesson09M/): **Put them together** —
  predict the voltage for each wheel speed, then use the measured speed to
  correct what the prediction got wrong. The driver and autonomous can
  use the same wheel-speed control.
- [Lesson 10C](../Lesson10C/): **Make two mechanisms cooperate** — after
  the bumper backs away and the distance settles, have the arm wag once.
  On a scoring robot you might wait until the arm is in position before
  releasing a game piece. Here the reward is a robot dog.

Next time you see the big robot, pick one job and ask: **What’s the goal?
What can we measure? Who gets to move the motor? How do we know we’re
done?** You’ve already answered those questions for a robot that fits on
your desk. Now you know what to look for on the one that doesn’t.

# Should we use `CommandV2` or `MagicBot`?

Commands2 builds actions as **command objects**. You can compose those objects into a sequence or group, then let the scheduler run them. MagicBot expresses simple actions as **component method calls** and multi-step behaviors as **state machines**. The closest equivalent to a factory such as `cmd.run()` depends on whether you need a one-cycle request, an ongoing behavior, or a routine that manages its own progress.

## Commands2 and MagicBot patterns

| Commands2 | Closest MagicBot pattern |
| --- | --- |
| `cmd.runOnce()` | Call a method once, for example on a button press or during a state's `initial_call`. |
| `cmd.run()` | Request an action every cycle from `teleopPeriodic()` or an active state. |
| `cmd.startEnd()` | Do startup work on state entry and define cleanup for the relevant exit paths. |
| `cmd.runEnd()` | Make a per-cycle request with a resettable default, or define explicit cleanup for persistent actions. |
| `cmd.waitSeconds()` | Use a `@timed_state`, with an empty body if the robot has no action to request during the wait. |
| `cmd.waitUntil()` | Check a condition in a `@state` and call `next_state()` when it becomes true. |
| `cmd.sequence()` | Name each state and transition to the next one. |
| `cmd.parallel()` | Request multiple actions in one state or run coordinated state machines. To mirror the group, advance when all participating actions finish. |
| `cmd.race()` | Check for the first finished action and end the remaining actions. |
| `cmd.deadline()` | Let the designated action determine when the group ends and end the remaining actions at that point. |
| `cmd.either()` | Use Python `if`/`else`. Evaluate the condition once at entry if the chosen branch should stay active. |
| `cmd.none()` | Skip the action or use `pass` where a body is required. |
| Default command | Apply fallback behavior in component `execute()` or issue a default request from the robot loop. |
| Subsystem requirements | Coordinate access explicitly when multiple behaviors can request the same component. |

The Commands2 scheduler uses subsystem requirements to resolve conflicts according to command interruption rules. In MagicBot, the code that makes or applies competing requests determines which one wins. Resettable requests handle outputs that should return to a default each cycle. Cleanup for persistent actions still belongs in the behavior that owns them. [Commands2 command factories](https://robotpy.readthedocs.io/projects/robotpy/en/stable/commands2.cmd/functions.html) · [MagicBot framework](https://robotpy.readthedocs.io/en/latest/frameworks/magicbot.html)

## 1. Simple actions

Suppose an intake should run while the driver's A button is held and stop on release.

### Commands2

In this example, `intake()` sets motor output and `stop()` clears it. `whileTrue()` schedules the command on press and cancels it on release. `runEnd()` supplies the cancellation behavior.

```python
from commands2 import cmd

# In the robot's bindings setup, with a CommandXboxController.
self.controller.a().whileTrue(
    cmd.runEnd(self.intake.intake, self.intake.stop, self.intake)
)
```

### MagicBot

The control method sets the desired output for this cycle. The component's `execute()` method writes it to the motor, and MagicBot resets the request to zero at the end of the control loop.

```python
import wpilib
from magicbot import will_reset_to


class Intake:
    motor: wpilib.PWMSparkMax
    power = will_reset_to(0.0)

    def intake(self):
        self.power = 0.8

    def eject(self):
        self.power = -0.8

    def execute(self):
        self.motor.set(self.power)
```

```python
# In the MagicRobot class, with a wpilib.XboxController.
def teleopPeriodic(self):
    if self.controller.getAButton():
        self.intake.intake()
```

While the button is held, `teleopPeriodic()` refreshes the request every cycle. On the first cycle after release, `execute()` writes the default of zero. This covers a common use of `cmd.run()`, `cmd.runEnd()`, and default commands. Here `motor` is an injected motor controller for the intake example. [MagicBot component and resettable APIs](https://robotpy.readthedocs.io/projects/utilities/en/stable/magicbot.html#resettable)

![MagicBot loop. Teleop reads the button and requests intake power when held. The intake component applies the requested or default output, and MagicBot resets the request at the end of the cycle.](images/magicbot-component-lifecycle.png)

## 2. Sequential actions

For an XRP autonomous routine, suppose you want to drive forward for two seconds, wait one second, then turn for half a second. In both snippets, `drive(forward, rotation)` takes normalized inputs. Use values appropriate for your drivetrain.

### Commands2

```python
from commands2 import cmd

auto = cmd.sequence(
    cmd.runEnd(
        lambda: drivetrain.drive(0.2, 0.0),
        drivetrain.stop,
        drivetrain,
    ).withTimeout(2.0),
    cmd.waitSeconds(1.0),
    cmd.runEnd(
        lambda: drivetrain.drive(0.0, 1.0),
        drivetrain.stop,
        drivetrain,
    ).withTimeout(0.5),
)
```

Each drive command stops the drivetrain when its timeout expires or when it is interrupted. The sequence specifies the order directly.

### MagicBot

```python
from magicbot import AutonomousStateMachine, timed_state

from components.drivetrain import Drivetrain  # Adjust to your project's layout.


class DriveAndTurn(AutonomousStateMachine):
    MODE_NAME = "Drive and Turn"

    drivetrain: Drivetrain

    @timed_state(first=True, duration=2.0, next_state="wait")
    def forward(self):
        self.drivetrain.drive(0.2, 0.0)

    @timed_state(duration=1.0, next_state="turn")
    def wait(self):
        pass

    @timed_state(duration=0.5)
    def turn(self):
        self.drivetrain.drive(0.0, 1.0)
```

This version assumes `drive()` sets per-cycle requests that default to zero. The drivetrain component applies those defaults during the wait and after the turn. The last timed state ends the routine when its duration expires. Commands2 is more compact for this straight-line sequence. MagicBot gives each phase a name and puts its outgoing transition next to its action. [MagicBot autonomous state machine API](https://robotpy.readthedocs.io/projects/utilities/en/stable/magicbot.html#state-machines)

![Autonomous sequence. Drive forward for 2 seconds, wait for 1 second, turn for 0.5 seconds, then finish.](images/drive-and-turn-sequence.png)

## 3. Conditional sequences

Suppose a shooter should spin up, wait until it reaches the desired RPM, then feed for one second. A MagicBot `StateMachine` can be a reusable high-level component that makes requests of the shooter and feeder components.

```python
from magicbot import StateMachine, state, timed_state

from components.feeder import Feeder
from components.shooter import Shooter


class ShootController(StateMachine):
    shooter: Shooter
    feeder: Feeder

    def shoot(self):
        self.engage()

    @state(first=True)
    def spin_up(self):
        self.shooter.spin_up()
        if self.shooter.at_speed():
            self.next_state("fire")

    @timed_state(duration=1.0, must_finish=True)
    def fire(self):
        self.shooter.spin_up()
        self.feeder.feed()
```

```python
# In the MagicRobot class, with a wpilib.XboxController.
def teleopPeriodic(self):
    if self.controller.getAButton():
        self.shoot_controller.shoot()
```

While the button is held, `shoot()` calls `engage()` each cycle. Releasing before the transition lets the spin-up state stop. Once the machine transitions to `fire`, `must_finish=True` allows it to finish the one-second state even if the button is released. An explicit `done()` can still stop the state machine. This example assumes the shooter and feeder use per-cycle requests with appropriate idle defaults.

Holding A through completion can start another cycle on a later call to `engage()`. For one shot per press, keep a latch that prevents re-engagement until the button has been released, while continuing to call `engage()` during the initial spin-up. The same component can be requested from autonomous or from another higher-level component. [MagicBot state machine API](https://robotpy.readthedocs.io/projects/utilities/en/stable/magicbot.html#state-machines)

![Shooter workflow. Spin up and check speed each cycle. Once at speed, keep spinning and feed for one second, then finish.](images/shooter-state-machine.png)

## 4. How the framework designs differ

| Feature | Commands2 | MagicBot |
| --- | --- | --- |
| Hardware abstraction | Subsystem | Low-level component |
| Reusable behavior | Command | High-level component or state machine |
| Complex behavior | Command groups, decorators, or custom commands | Named states and explicit transitions |
| Dependencies | Pass subsystems and other dependencies explicitly | Inject components or hardware through annotations |
| Resource arbitration | Scheduler enforces declared requirements | Behavior or component code resolves competing requests |
| Execution | Scheduler runs active commands | Robot loop calls component `execute()` methods |
| Default behavior | Default commands | Per-cycle defaults and component logic |
| Operator bindings | Trigger objects | Python conditionals in the robot loop |
| Sequential composition | Compact list of commands | Named states can take more code |
| Branching or returning to an earlier step | Use conditional composition or implement the behavior in a command | Call `next_state()` when the transition condition is met |

## 5. What this means for your XRP and FRC projects

For Team 1719's move from Java to Python, it helps to identify what the students already get from `commands2.cmd`. If they regularly assemble autonomous routines from existing actions or depend on subsystem requirements to coordinate controls, Python Commands2 preserves that workflow. If much of their teleop code consists of simple recurring requests, MagicBot can make the code more direct. Its state machines are also a good fit for behaviors whose transitions depend on sensors or operator input.

The XRP is a good place to compare them. A manual drive method can work as a per-cycle component request in MagicBot. Driving for a fixed time, waiting, and turning shows how succinct Commands2 sequences can be. The shooter example shows where named states begin to pay off. If you choose MagicBot, lean on component methods and state machines before building a command-factory layer of your own.

The snippets illustrate the framework patterns and require project-specific component definitions and wiring. The Commands2 snippets use the camelCase factory names from the original examples. Some RobotPy versions document snake_case names such as `run_end` and `wait_seconds`. Check the API for the version installed in your project.

## References

- [MagicBot framework and philosophy](https://robotpy.readthedocs.io/en/latest/frameworks/magicbot.html)
- [MagicBot component and state machine API](https://robotpy.readthedocs.io/projects/utilities/en/stable/magicbot.html)
- [Commands2 command factories, stable reference](https://robotpy.readthedocs.io/projects/robotpy/en/stable/commands2.cmd/functions.html)
- [Commands2 command factories, latest reference](https://robotpy.readthedocs.io/projects/robotpy/en/latest/commands2.cmd/functions.html)
