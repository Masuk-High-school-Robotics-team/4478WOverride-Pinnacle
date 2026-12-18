# Auton functions

Add route steps in [`src/autons.cpp`](src/autons.cpp). With the robot enabled in driver control, the controller D-pad runs `run_left_route()` with Left, `run_right_route()` with Right, or `run_skills_route()` with Up. Down cancels the current route. This branch starts routes from the controller selector in [`src/main.cpp`](src/main.cpp). The PROS `autonomous()` callback is empty.

Include `autonfunctions.hpp` for the route helpers, `autons.hpp` for the route names and cancellation helpers, and `motion/motion.hpp` for the full PID API.

## Drive and turn

These helpers use the tuned PID settings and wait for the movement to settle, time out, or stop. They return `void`. Use the `motion::` equivalents when the next step depends on whether the move succeeded.

| Function | What it does | Example |
| --- | --- | --- |
| `driveInch(inches)` | Drives a relative distance in inches while holding the starting heading. Positive goes forward and negative goes backward. Timeout is 5,000 ms. | `driveInch(-12)` backs up 12 inches. |
| `drivePID(motorDegrees)` | Converts signed drive motor degrees into inches and calls `driveInch()`. One motor revolution is 360°. | `drivePID(360)` drives forward one motor revolution. |
| `turnPID(degrees)` | Turns relative to the current heading. Positive is clockwise and negative is counterclockwise. Timeout is 3,500 ms. | `turnPID(-45)` turns 45° counterclockwise. |
| `turntoPID(heading)` | Turns to an absolute field heading by the shortest direction. Timeout is 3,500 ms. | `turntoPID(90)` faces the field's +X direction. |

Starting at a heading of 30°, `turnPID(90)` aims for 120° while `turntoPID(90)` aims for 90°.

## Move to field coordinates

The field pose is `(x, y, heading)`. Position is in inches and heading is in degrees, increasing clockwise. At 0°, forward is +Y and the robot's right is +X. Set the pose once at the start of a route to match the robot's placement. A pose reset changes the coordinates in software.

| Function | What it does | Example |
| --- | --- | --- |
| `motion::setPose(x, y, heading)` | Sets where the robot is on the field. Returns `false` if a motion command owns the drivetrain, odometry is unhealthy, or the pose is invalid. | `motion::setPose(0, 0, 0)` uses the starting position and direction as the origin. |
| `motion::getPose()` | Reads the latest tracked pose. The fields are `x`, `y`, and `theta`. | `const auto heading = motion::getPose().theta;` |
| `motion::driveDistance(inches, options)` | Drives a signed relative distance in inches and holds the starting heading. | `motion::driveDistance(24, motion::Options{5000})` |
| `motion::turnBy(degrees, options)` | Turns by a signed angle from the current heading. Relative turns can exceed one full revolution. | `motion::turnBy(-90, motion::Options{3500})` |
| `motion::turnToHeading(heading, options)` | Turns to a field heading by the shortest direction. | `motion::turnToHeading(90, motion::Options{3500})` |
| `motion::moveToPoint(x, y, options)` | Turns toward the point, drives straight to it, and checks how close it got. | `motion::moveToPoint(12, 24, motion::Options{8000})` |
| `motion::moveToPose(x, y, heading, options)` | Moves to the point, turns to the final heading, and checks the position again. | `motion::moveToPose(12, 24, 90, motion::Options{10000})` |

All five movement commands are blocking. A point or pose move uses one timeout for all of its stages. Each stage starts after the previous one succeeds.

### Motion options and results

`motion::Options{5000}` sets a 5,000 ms timeout with the tuned settings. The options apply to that call.

| Option | What it controls |
| --- | --- |
| `timeoutMs` | Total time allowed for the move in milliseconds. Use a positive value. |
| `maxVoltage` | Optional output cap in millivolts, up to 12,000. The tuned caps are 11,000 for driving and 6,000 for turning. An override applies to all stages. |
| `acceleration` | Optional output ramp limit in millivolts per second. The tuned values are 48,000 for driving and 60,000 for turning. An override applies to all stages. |
| `pointTolerance` | Allowed distance from the requested point in inches. Defaults to 2. |
| `telemetry` | Prints motion details and results to the PROS terminal. Defaults to `true`. |
| `distance`, `headingHold`, `turn` | The tuned PID profiles for distance, straight-drive heading correction, and turning. Defaults are in [`include/motion/config.hpp`](include/motion/config.hpp). |

Check the returned `motion::Result` before starting a step that depends on reaching a target. `motion::resultName(result)` turns a result into text for logging.

| Result | Meaning |
| --- | --- |
| `settled` | The move met its target criteria. |
| `timedOut` | The allotted time ran out. |
| `cancelled` | The move lost drivetrain access or could not start. Down, a disconnect, disabling the robot, and an already active motion command can cause this. |
| `sensorFault` | A required odometry reading was invalid or stale. |
| `positionNotReached` | The final position is outside `pointTolerance`. |
| `invalidOptions` | A target, timeout, or motion setting was invalid. |

For example, put this inside one of the route functions in `src/autons.cpp`.

```cpp
if (!motion::setPose(0, 0, 0)) return;

motion::Options options{10000};
options.maxVoltage = 6000;

const auto result = motion::moveToPose(12, 24, 90, options);
if (result != motion::Result::settled) return;

clawToggle();
auton_delay(150);
```

## Cascade lift and claw

The lift position starts at zero when the program initializes. A position move holds the lift after reaching its target, timing out, or being cancelled. Give `cascadeUp` and `cascadeDown` a travel amount in **lift motor degrees** and a speed in RPM. The default and maximum speed are both 200 RPM.

| Function | What it does | Example |
| --- | --- | --- |
| `cascadeUp(degrees, velocity = 200)` | Raises the lift by the requested amount and waits for the lift motors to reach their targets. | `cascadeUp(600, 150)` raises it by 600 motor degrees at up to 150 RPM. |
| `cascadeDown(degrees, velocity = 200)` | Lowers the lift by the requested amount and waits. The requested travel is limited by the startup zero. | `cascadeDown(400)` lowers it by up to 400 motor degrees. |
| `cascadeTime(timeMs, velocity = 100)` | Runs the lift for the given milliseconds at signed motor power from −127 to 127, then holds it. Negative power raises it and positive power lowers it. This helper uses time and power, so it can run past the startup zero. | `cascadeTime(250, -60)` raises for up to 250 ms. |
| `cascadeStop()` | Sets all lift motors to hold and brakes them immediately. | `cascadeStop()` |
| `clawOpen()` | Calls `claw.extend()` and returns immediately. | `clawOpen()` |
| `clawClose()` | Writes a high output to the pneumatic port. On the current configuration `clawOpen()` also drives the port high. | `clawClose()` sends the high signal. |
| `clawToggle()` | Flips the pneumatic's tracked extension state immediately. Use `auton_delay()` if the next step needs time for the piston to move. | `clawToggle();` |

For an explicit piston retraction, call `claw.retract()` after checking `auton_cancel_requested()`.

### Raise or lower the cascade while driving

Use `runTogether(background, foreground)` to run a lift sequence and a drive sequence at the same time. The first lambda runs on a separate task. The second runs on the route's task. `runTogether` waits for both to return. Keep each sequence on its own mechanism, since only one motion command can own the drivetrain at a time.

```cpp
// Inside a route, raise the cascade while driving forward.
const double liftTravel = 600;
if (!runTogether(
        [liftTravel] { cascadeUp(liftTravel, 150); },
        [] { driveInch(24); })) return;

// Both calls have returned by this point.
auton_delay(150);
```

Capture local values by value in the background lambda, like `[liftTravel]`. `runTogether()` returns `false` if the pair could not start or was cancelled. A `true` return means both callbacks finished. Each motion result still needs its own check, and the cascade helpers return `void` when the lift reaches its target or times out.

```cpp
// Inside a route, lower the cascade while backing up.
motion::Result driveResult = motion::Result::cancelled;
const bool finished = runTogether(
    [] { cascadeDown(400, 150); },
    [&driveResult] { driveResult = motion::driveDistance(-12, motion::Options{5000}); });

if (!finished || driveResult != motion::Result::settled) return;
clawToggle();
```

You can also put a turn or `moveToPoint()` in the foreground, or add multiple lift steps in the background. To start the lift partway through a drive, call `auton_delay()` at the start of the background lambda. Keep using cancellation-aware helpers in both lambdas so Down can end the route promptly.

## Basic drivetrain helpers

The relative position helpers use the drivetrain's configured encoder units, which odometry sets to **motor rotations**. Their speed argument is RPM and the default is 100. The timed helpers use signed motor power from −127 to 127 and default to 100.

| Function | What it does | Example |
| --- | --- | --- |
| `driveForward(amount, velocity = 100)` | Starts a forward relative motor move and returns immediately. | `driveForward(2, 100)` starts a two-rotation move. |
| `driveBackward(amount, velocity = 100)` | Starts a backward relative motor move and waits for the motors to slow down or the route to cancel. | `driveBackward(2, 100)` |
| `turnLeft(amount, velocity = 100)` | Moves the drive sides opposite ways for a left turn and waits for them to slow down. The amount is motor travel. | `turnLeft(1, 100)` |
| `turnRight(amount, velocity = 100)` | Moves the drive sides opposite ways for a right turn and waits for them to slow down. The amount is motor travel. | `turnRight(1, 100)` |
| `driveTime(timeMs, velocity = 100)` | Drives both sides at a fixed power for the given milliseconds, then stops in coast mode. Negative power goes forward. | `driveTime(400, -60)` |
| `turnTime(timeMs, velocity = 100)` | Drives the sides at opposite power for the given milliseconds, then stops in coast mode. Positive power turns clockwise. | `turnTime(250, 60)` |
| `driveStop(brakeMode)` | Brakes both sides using the supplied mode. Options include `pros::E_MOTOR_BRAKE_COAST`, `pros::E_MOTOR_BRAKE_BRAKE`, and `pros::E_MOTOR_BRAKE_HOLD`. | `driveStop(pros::E_MOTOR_BRAKE_BRAKE)` |

## Delays, cancellation, and motion setup

| Function | What it does | When to use it |
| --- | --- | --- |
| `auton_delay(durationMs)` | Waits for the given milliseconds and returns early if the route is cancelled. | `auton_delay(250)` after a claw command. |
| `auton_cancel_requested()` | Returns `true` after Down is pressed, the controller disconnects, or the robot is disabled. Cancellation stays set until the next route selection. | `if (auton_cancel_requested()) return;` inside custom loops. |
| `motion::initialize()` | Calibrates the IMU and starts odometry and the motion watchdog. Returns `true` when odometry initialized successfully. | Already called at program startup. |
| `motion::beginAutonomous(cancelRequested)` | Enables PID movement for the route and accepts an optional cancellation callback. | The selector calls `motion::beginAutonomous(auton_cancel_requested)` before running a route. |
| `motion::endAutonomous()` | Revokes drivetrain access from autonomous and driver commands, then brakes. | Already called when the route ends or the robot is disabled. |
| `motion::stop()` | Revokes the current PID command and brakes the drivetrain. The current route can still issue another move. | Call to interrupt an active motion command. |
| `stopAutonActions()` | Ends any `runTogether` background task and holds the lift. | Called by route cleanup after `motion::endAutonomous()`. |
| `motion::status()` | Returns the current motion subsystem status as text. | Read for diagnostics. |
| `motion::driverTakeover()` | Revokes autonomous motion and enables joystick drive. | Call from driver-control setup when switching to joystick driving. |
| `motion::tank(left, right)` | Applies the joystick curve to signed left and right inputs in the −127 to 127 range. | Call during driver control after `motion::driverTakeover()`. |

The route selector already handles drivetrain access and cleanup. A normal route just contains movement calls, mechanism calls, and any result checks needed for the next step.
