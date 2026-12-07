# ServoSwerveJava

The Java code for **Swervo**, a mostly 3D-printed swerve robot built with FTC
parts: four coaxial modules, each with a REV HD Hex drive motor and a hobby
servo that steers it. This repository is a fork of FIRST's
[FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController)
(SDK 12.0), so it's a complete Android Studio project: clone it, open it, and
press Run.

The robot itself (design, printing and build) is documented in
[ServoSwerve](https://github.com/john-j-oneill/ServoSwerve).

## Getting it onto the robot

1. Clone this repository and open the folder in Android Studio.
2. On the Control Hub, make a robot configuration with these names: motors
   `Swerve0` to `Swerve3`, servos `SSwerve0` to `SSwerve3`, and the built-in
   `imu`. Module 0 is back-left, 1 back-right, 2 front-right, 3 front-left.
3. Plug in the Control Hub (or connect to its Wi-Fi and
   `adb connect 192.168.43.1:5555`) and press Run.
4. Run **Calibrate Swerve** once (see below), then drive with **FullSwerve (Java)**.

The first install from Android Studio asks to uninstall the hub's existing
Robot Controller app, because it's signed with a different key. That's
normal: robot configurations and Blocks OpModes live in `/sdcard/FIRST/` and
survive it.

The unit tests (kinematics, steering, calibration, odometry, record and
replay, and more) run on a laptop, no robot needed:

```bash
./gradlew :TeamCode:testDebugUnitTest
```

## OpModes

| OpMode | Type | What it does |
|---|---|---|
| FullSwerve (Java) | TeleOp | The main TeleOp, driven from gamepad 2 (see `TeleOpDriver`). |
| Dance Swerve (Java) | TeleOp | Outreach mode: a USB dance mat drives, a team member's gamepad overrides. |
| Calibrate Swerve | TeleOp | Step-by-step steering and encoder calibration, saved on the hub. |
| Record Auto | TeleOp | Drive an autonomous and save it to a slot. |
| Replay Auto | Autonomous | Plays a recorded slot back, correcting toward the recorded path. |
| Swerve Self Test | Autonomous | Runs through every move with no gamepad, then returns to its start. |
| Tower Hunter | TeleOp | Outreach game: finds block towers with a webcam and knocks them down. |

## Layout

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/swerve/
  FullSwerveTeleOp.java       the TeleOp
  DanceSwerveTeleOp.java      outreach TeleOp: a dance mat drives, a gamepad overrides
  TowerHunter.java            outreach game: find block towers with the webcam, knock them down
  TowerFinder.java            tells standing towers from scattered blocks in colour blobs
  TeleOpDriver.java           gamepad -> drive command (shared by TeleOp and Record Auto)
  CalibrateSwerve.java        step-by-step steering calibration, saved on the hub
  SwerveCalibration.java      loads and saves the calibration file
  RecordAuto.java             drive an autonomous and save it to a slot
  ReplayAuto.java             the autonomous that plays a slot back
  Recording.java              the recorded samples, CSV format and replay maths
  AutoStorage.java            numbered recording slots on the hub
  SwerveSelfTest.java         runs through the moves with no gamepad, saying what to look for
  SwerveDrive.java            the four modules: hardware names, layout, odometry
  SwerveModule.java           one motor + one steering servo
  SwerveKinematics.java       robot velocity -> per-module heading and speed
  SteeringMath.java           heading -> servo position, flipping the wheel when that's shorter
  SwerveOdometry.java         position from drive encoders, wheel directions and the IMU
  HeadingController.java      proportional heading hold
  DriveCommand.java           a vx / vy / omega command
  Dashboard.java              also sends telemetry to FTC Dashboard
  DashboardMap.java           draws the robot, its wheels and its trail on Dashboard's field
TeamCode/src/test/java/...    unit tests, runnable on a laptop
blocks/                       the original Blocks OpModes this was ported from
                              (.blk re-uploads to the Robot Controller; .js is what Blocks generates)
config/                       a starting calibration file
```

`SwerveKinematics`, `SteeringMath`, `HeadingController`, `SwerveOdometry` and
`Recording` use no FTC classes, so they're tested without a robot, and an
autonomous path follower can drive through `SwerveDrive.drive(vx, vy, omega)`
the same way the TeleOp does.

## FTC Dashboard

The OpModes send their telemetry to [FTC Dashboard](https://acmerobotics.github.io/ftc-dashboard/)
too: on the hub's Wi-Fi, open `http://192.168.43.1:8080/dash`. The library is
already in `build.dependencies.gradle`.

> **Using this at a competition? Turn the Dashboard off.** It's great for
> practice and tuning, but rule R704 D of the 2026-27 competition manual
> allows streaming only through the Driver Station app, and names FTC
> Dashboard among the prohibited third-party streaming services (as well as
> banning continuous video streams). Our reading is that it must be off on
> the robot, not just unconnected. Before an event, set `Dashboard.ENABLED`
> to `false` (in `Dashboard.java`) and redeploy, which stops everything these
> OpModes send to it, and turn off the Dashboard library itself (see its
> documentation, or build without it). If in doubt, talk to your friendly
> local robot inspector or ask on the official FTC Q&A forum.

On the Dashboard:

- **Field view**: every OpMode draws the robot where odometry thinks it is,
  as a black outline with a red line to its front (turned by the IMU heading,
  so on a box it never turns), a short yellow line on each wheel showing which
  way it points, a green arrow showing which way and how hard it drives, and
  a blue trail. Record Auto and Replay Auto also draw the recorded path in
  grey. The background is a plain field of grey tiles rather than a season's
  field picture (`SHOW_FIELD_IMAGE` turns that back on). The robot starts in
  the middle of the field, facing +y; move or turn
  the drawing with `MAP_START_X_IN`, `MAP_START_Y_IN` and `MAP_ROTATION_DEG`.
- **Configuration**: the tunable numbers (speeds, the arc rate, heading and
  replay gains, the servo speed estimate, calibration step sizes, map
  settings) show up in groups named "Swerve ..." and can be changed while an
  OpMode runs. Changes last until the app restarts, so copy values you like
  into the code. Steering offsets, servo scales and encoder scaling aren't
  there: they come from the calibration file when an OpMode starts.

No gamepad? **Swerve Self Test** (an Autonomous) steps through steering
poses, driving forward and sideways, turning, and the dance mat arcs on its
own, and says on the Driver Station what each wheel should be doing. Its last
5 seconds drive back to the start using odometry alone. On a box it checks the
steering; on the floor (about 5 x 5 feet, start marked with tape) the distance
from the tape mark at the end shows how far odometry drifted.

## Dance mat mode

**Dance Swerve (Java)** is a port of the DanceSwerve Blocks OpMode, for
outreach events. Visitors drive with a USB dance mat plugged in as gamepad 1:

- Arrows: B forward, A back, X left, Y right (two at once for a diagonal).
- Bottom corners (bumpers): turn on the spot.
- Top corners, held: **arc** left or right. The direction of travel sweeps
  round at 45 degrees a second while the IMU holds the robot's heading, so
  held for 8 seconds the robot drives a full circle without turning, which
  only swerve can do. Stepping off and on starts a new arc from straight
  ahead. `ARC_DEG_PER_SECOND` sets how tight the circle is; its size also
  grows with the speed.

A team member on gamepad 2:

- Left trigger: speed, 0.1 up to 0.5.
- Hold right trigger: take over with the sticks; the mat is ignored.
- X: field-centric on or off for the arrows, so "forward" stays "away from
  the mat" however the robot has turned.
- Y: reset the heading, so the way the robot faces now is "forward".

Which buttons the top corners are is a guess (the triggers) until tried with
the mat; telemetry lists every gamepad 1 button held, and `topLeftCorner()` /
`topRightCorner()` in the OpMode are the two lines to change.

## Tower Hunter

An outreach game: kids build towers from Into The Deep samples (red, blue and
yellow blocks) and Swervo hunts them down. It needs a USB webcam (a Logitech
C920 works) named `Webcam 1` in the robot configuration, mounted low at the
front and tilted slightly down.

The SDK's colour blob detector finds red, blue and yellow blobs (green is
there too, off by default). Each sample in a tower is its own blob, and a
sample lying flat is over twice as wide as tall, so `TowerFinder` joins blobs
that touch into groups, remembering their member blobs. A tower is a group at
least as tall as it is wide (scattered samples make wide, flat groups) with at
least three colour bands going up (`MIN_BANDS`), like red-blue-red. Touching
blocks of one colour merge into one blob, so bands are also the blocks the
camera can be sure of; and a red shirt over blue jeans is only two bands. So
the rule for kids is "build a stripy tower": at least three blocks, with
neighbouring blocks in different colours. It goes for the tower lowest in the
image, which is the closest.

The hunt:

1. **Patrol**: crab-walk slowly across the pen while the googly eyes sweep
   left and right (driving one way while looking another, which only swerve
   can do). Odometry keeps it within `PEN_RADIUS_IN` of where the hunt
   started, turning back toward the middle at a random angle, so start it in
   the middle of the pen.
2. **Lock on**: stop and turn until the tower is dead ahead.
3. **Prime**: a short pause while the wheels swing to point forward.
4. **Charge**: high speed (`CHARGE_SPEED`) at the tower, still steering at
   it while it's in view, and carrying on `FOLLOW_THROUGH_IN` past where it
   dropped out of view. Limits on distance, time and distance from the middle
   stop a charge that misses.
5. **Back up**, and patrol again in a new direction.

After `GIVE_UP_SECONDS` of patrolling without spotting a tower, it wiggles its
wheels in victory. A counter keeps score of towers smashed (and missed).

Gamepad 2: A starts hunting (with the robot in the middle of the pen), B stops
(the dance mat drives until then), hold the right trigger to take over, X
resets the counter, Y resets the heading.

The Dashboard's camera view shows what the robot decided, drawn by
`TowerVision`: every blob outlined in its colour, groups that aren't towers in
grey with the reason ("2 bands", "too flat", "too short"), towers in green with
their band count, and the target in magenta with its bearing and a line from
the robot's aim, plus the hunt status along the top. Handy for explaining to
kids why their tower does or doesn't count. Here's a mock-up (a made-up scene
on the left; the right uses the real TowerFinder's decisions and the same
drawing as the robot):

![Mock-up of the labelled camera view](doc/images/tower-hunter-camera-mock.png)

The camera picture is a continuous video stream, which competition rules
don't allow (see the FTC Dashboard section above): `Dashboard.ENABLED = false`
turns it off, and Tower Hunter still finds and hunts towers without it.

Every setting is in the "Swerve Tower Hunter" group: which colours to hunt, the
band, size and shape thresholds, how much of the top of the image to ignore
(`ROI_TOP`, so people beyond the walls don't count; applied at init), and the
speeds. Tilting the camera down so the pen floor fills the view still helps,
for example against a kid in a striped top.

## Calibrating the steering

Run **Calibrate Swerve** with the robot on a box so the wheels are off the
ground; it works from either gamepad and explains each step on the Driver
Station. For each module you:

1. line the wheel up straight ahead with the D-pad,
2. turn it half a turn and line it up again (the servo travel between the two
   gives that servo's scale),
3. spin the wheel and say whether its top moves toward the front or the back
   (which decides the offset, and so which way is forward).

A last step measures the drive encoders for odometry: put the robot on the
field, drive it straight for a known distance (24 in, one tile, by default;
longer is more accurate) with heading hold, and it works out ticks per inch.

Each result is saved straight away to
`/sdcard/FIRST/settings/swerve_calibration.properties` on the hub, which
survives restarts and reinstalls. Both OpModes read it at init and fall back to
the defaults in `SwerveDrive.java` without it. A test mode then points all four
wheels with the sticks so you can check the result.

[`config/swerve_calibration.properties`](config/swerve_calibration.properties)
is a starting file holding the Blocks version's values and the encoder scaling
worked out from the parts. To put it (or a saved copy) on a hub, create the
folder first, since a fresh Control Hub may not have it:

```bash
adb shell mkdir -p /sdcard/FIRST/settings
```

```bash
adb push config/swerve_calibration.properties /sdcard/FIRST/settings/
```

To keep a copy of a hub's calibration:

```bash
adb pull /sdcard/FIRST/settings/swerve_calibration.properties
```

The OpModes create the folder themselves when they save.

## Record and replay autos

**Record Auto** (a TeleOp) lets you drive an autonomous and saves it;
**Replay Auto** (an Autonomous) plays it back. Up to 5 recordings are kept in
`/sdcard/FIRST/swerve_autos/slot1.csv` to `slot5.csv` on the hub.

1. Run Record Auto. Drive to the starting spot (gamepad 2, same controls as
   TeleOp), pick a slot with the D-pad and press A.
2. Recording starts when you move a stick and lasts up to 30 seconds, or until
   you press B. Then A saves it to the slot, B throws it away, and you can
   record again straight away.
3. Run Replay Auto, pick the slot with the D-pad during init, put the robot back
   on the same spot facing the same way, and press start.

Each sample stores the drive command relative to the field, the robot's
heading and its position from odometry. On replay the recorded command is the
starting point; on top of that the robot is pulled toward the recorded position
(0.03 power per inch off, up to 0.3) and turned toward the recorded heading.
When the recording ends it keeps correcting for up to 1.5 s to finish on the
right spot. The gains are in `Recording.Tuning`.

**Odometry** adds up how far each wheel rolled (drive encoders) in the
direction it points, and rotates that onto the field with the IMU heading. The
servos don't report where they are, so the wheel directions are a guess: where
each servo was told to go, slowed to about how fast an MG996R turns
(`SwerveModule.SERVO_SPEED_PER_SECOND`). That, and wheel slip, are why it
won't be perfect. In a simulation with a 20% weaker battery and slower servos
on replay, position tracking cut the end error from 5 inches to under half an
inch, but a real robot will do worse than that.

**Measure the encoder scaling before trusting it**, with the driving-distance
step of Calibrate Swerve. Until then odometry uses about 40.9 ticks per inch,
worked out in `SwerveDrive.java` from the parts: a REV HD Hex motor (28 ticks
per turn), an UltraPlanetary "12:1" gearbox (really about 10.48:1), no extra
gearing in the module, and a 58 mm wheel. To check it, press Y in the TeleOp to zero the position and
drive a known distance. Then
spin it on the spot a few times: x and y should stay near 0. If they wander,
your modules may turn the wheel a little when they steer (common when the
drive shaft runs through the steering gears), which odometry would need to
subtract.

The files are plain CSV (`t,vx_field,vy_field,omega,heading_deg,x_in,y_in`;
recordings made before odometry, without the last two, still replay), so you can
copy them off with `adb pull /sdcard/FIRST/swerve_autos/` and tidy or plot
them on a laptop.

## How it differs from the Blocks version

Checked against the original JavaScript on 20,000 random gamepad, heading and
servo states: strafe and turn commands match exactly, and so does every
servo position and motor power except in these deliberate changes:

- **Modules hold their heading when the robot stops.** In Blocks, letting go of
  the sticks asked for a heading of `atan2(0, 0)`, so every module swung to the
  same angle each time.
- **A flipped heading is never past the servo's range.** With the Blocks
  version's 1.08 servo scale, about 27 degrees of module rotation is out of the servo's reach.
  Blocks could pick the flipped direction even when that was out of reach, so
  the servo stopped at 1 and the wheel pointed the wrong way.
- **Wheel speeds are scaled down together** if any would go over full power.
  With the current speed limits that only happens when a stick is pushed
  all the way into a corner while also turning.
- The LED colour is only sent when the mode changes, and motor power only when
  it changes, which saves loop time.
- Dropped: telemetry for `leftFrontPower` and friends, which were never set,
  and the unused `SwerveDrive`, `SwerveTurnInPlace` and `SwerveDriveStraight`
  functions. Telemetry now shows each module's servo position and power.

The math now uses one convention throughout (x right, y forward, angles
counter-clockwise in radians) instead of the Blocks mix of negated yaws and
0..1 angle fractions. The `+0.5` in `SteeringMath.headingToTurns` keeps your
servo offsets valid.

## Worth checking

- **Field-centric heading.** The robot turns until its heading matches the
  right stick's angle, where 0 is pushing right. So pushing up turns the robot
  90 degrees left rather than pointing its front up. This is how the Blocks
  version behaved; if that wasn't intended, set
  `STICK_TO_HEADING_OFFSET_DEG = -90` in `TeleOpDriver`.
- **Module positions** are corners of a 2x2 square, as in Blocks; they set how
  hard the robot turns against how fast it strafes. `ChassisRadiusInches` was
  declared there but never used.

## Toward RoadRunner and autonomous

- RoadRunner's quickstart ships mecanum and tank drive classes, not swerve, so
  you'd write a drive class that turns RoadRunner's commanded robot velocity
  into `SwerveDrive.drive(vx, vy, omega)`. Most of the work is in
  `SwerveKinematics` already, but its inputs are motor power, not inches per
  second, so you'd add a feedforward (kS, kV) like the quickstart's.
- Servo steering has no feedback: `getPosition()` returns where the servo was
  told to go, not where it is. Counting drive-motor ticks won't tell you where
  the robot went, so use separate odometry: two dead-wheel pods, ideally on a
  goBILDA Pinpoint, which RoadRunner's quickstart already supports.
- A wheel that is still turning to its new heading pushes the robot the wrong
  way. Scaling each wheel's power by the cosine of its steering error, or
  waiting for the servos to settle before driving, smooths that out; it
  matters more for following a path than for TeleOp.

## Updating the FTC SDK

Use GitHub's **Sync fork** button (or merge `master` from
FIRST-Tech-Challenge/FtcRobotController). FIRST rewrites `README.md` with each
release, so expect a conflict there: keep this file. Their release notes are
in their repository.

## History

The code was developed in the `ftc-swerve/` folder of
[john-j-oneill/hondar-kutxa](https://github.com/john-j-oneill/hondar-kutxa/tree/main/ftc-swerve);
its step-by-step history is in pull request
[john-j-oneill/hondar-kutxa#6](https://github.com/john-j-oneill/hondar-kutxa/pull/6).
