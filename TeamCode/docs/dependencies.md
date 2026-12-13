# Dependencies: the libraries we build on

Our code is built on the FTC SDK and a handful of libraries written by other FTC teams. Gradle downloads them when the project syncs; the versions are listed in `build.dependencies.gradle` (and Sloth's in `TeamCode/build.gradle`). This page says what each one does, why we use it, and where its official documentation is.

| Library | Version we use | In one line |
| --- | --- | --- |
| [FTC SDK](#ftc-sdk) | 12.0.0 | FIRST's own code: OpModes, the hardware map, motors, servos, telemetry |
| [Pedro Pathing](#pedro-pathing) | 3 (`revhub` 3.0.2, `tuning` 1.0.3) | Knows where the robot is and drives it there |
| [Ivy](#ivy) | 1.1.1 | Commands: actions that run over many loops without blocking each other |
| [Sloth](#sloth) | 0.3.2 (the `Load` Gradle plugin) | Installs code changes in seconds instead of minutes |
| [Panels](#panels) | `fullpanels` 1.0.20 | A dashboard in a web browser: telemetry, graphs, live-tunable values |
| [Limelight 3A](#limelight-3a) | (camera; its class is in the SDK) | The camera that sees AprilTags and balls |
| [goBILDA Pinpoint](#gobilda-pinpoint) | (device; its driver is in the SDK) | Odometry: tracks the robot's position |
| [JUnit and Mockito](#junit-and-mockito) | JUnit 4.13.2, Mockito 5.14.2 | Unit tests on a laptop |

Version numbers here were copied from our build files on 13 December 2026. If they change, the build files are right and this table is out of date.

## FTC SDK

FIRST's software for the Robot Controller. It gives us the `OpMode` and `LinearOpMode` classes, the `hardwareMap` for finding devices by their configuration name, the motor and servo classes (`DcMotorEx`, `Servo`), gamepads, telemetry, and drivers for devices such as the Limelight 3A, the Pinpoint and the REV Blinkin.

The `FtcRobotController` folder is the SDK's app. We don't edit it.

Documentation: [FTC Docs](https://ftc-docs.firstinspires.org/).

## Pedro Pathing

**What it is.** In its own words, Pedro Pathing is a "path following library". Given a path (straight lines and smooth curves across the field), it drives the robot along it, correcting as it goes when the robot is pushed off course. It is the most widely used pathing library in FTC.

**Why we use it.**
- **It knows where the robot is.** Pedro reads a *localizer* (for us, the Pinpoint) every loop and keeps the robot's *pose*: its x and y position on the field in inches, and its heading.
- **It drives autonomous paths** (`TestAuto` and the Looping Autos follow Pedro paths).
- **It helps in TeleOp too.** `TeleOpDrive` uses Pedro's manual drive for field-centric driving and its heading lock, and auto-aim turns the robot to a heading through it.
- **It has tuners** that measure the robot and work out the drive gains for us.

**Ideas you need.**
- **Follower**: the object that does the work. `Constants.create()` builds ours; call `follower.update()` every loop, then read `follower.pose()`.
- **Pose**: a position and heading, for example `new Pose(72, 10.44, Math.toRadians(90))`. (72, 72) is the field centre. The units are inches and radians.
- **Localizer**: where the pose comes from. Ours is `PinpointLocalizer`.
- **Drivetrain**: what turns drive commands into motor powers. Pedro comes with ones for common drivetrains; we wrote our own, `kiwi/Kiwi.java`, for our three-wheel Kiwi drive.
- **Foresight**: Pedro 3's drive control algorithm. It predicts where the robot will stop if it brakes now, which lets it drive fast without overshooting. Its gains are in `Constants.foresightConfig`.
- **Tuners**: Pedro 3 has an automatic tuning system that runs on the robot. The tuners we use are listed in `pedro/Tuning.java`, and their results go into `pedro/Constants.java`.

Pedro 3 is a full rewrite of Pedro, so guides and examples written for Pedro 1 or 2 may not work with our code. Check that what you are reading is for Pedro 3.

Our project began as a copy of Pedro's Quickstart, which is why the Git remote called `upstream` points at `Pedro-Pathing/Quickstart`.

Documentation: [pedropathing.com/docs](https://pedropathing.com/docs), including [what's new in Pedro 3](https://pedropathing.com/docs/pathing/pedro3). Source: [github.com/Pedro-Pathing](https://github.com/Pedro-Pathing).

## Ivy

**What it is.** Ivy is a command library from the Pedro Pathing team. A **command** is one action the robot takes over time, such as "turn to face the HIVE" or "wait until the flywheel is at speed, then open the gate".

**Why we use it.** The robot does several things at once. In TeleOp the driver may be driving while the gunner aims and launches. Each of those can take many loops, and none of them may stop the loop to wait. Writing all of that as one big `loop()` full of flags gets confusing fast. With Ivy, each action is a separate command, and the **Scheduler** runs a small step of every running command once per loop, one after another on the same thread.

**Ideas you need.**
- A command has up to four parts: `start()` runs once when it is scheduled, `execute()` runs every loop, `done()` says whether it has finished, and `end()` runs when it finishes or is interrupted.
- `Scheduler.schedule(command)` starts a command; `command.cancel()` stops it; `Scheduler.execute()` (once per loop) runs them all.
- **Requirements** are the parts of the robot a command uses. Two commands that need the same part can't both run.
- **Priority** decides who wins when they clash. The rules for what happens to the loser (it ends, waits, or is suspended and carries on later) are set on each command.

Our requirements and priorities are in `commands/Requirements.java`, with a comment explaining the choices. `commands/RobotCommands.java` is the easiest place to see how a command is built:

```java
return Command.build()
        .setStart(intake::reverse)              // when it starts
        .setDone(() -> !held.getAsBoolean())    // finished once the trigger is let go
        .setEnd(end -> intake.stop())           // when it ends, for whatever reason
        .requiring(Requirements.INTAKE)         // it uses the intake
        .setPriority(Requirements.DRIVER_ASSIST);
```

Our autonomous OpModes build their routines from Ivy's ready-made commands, such as `sequential(...)`, `waitUntil(...)` and `instant(...)`, and Ivy's Pedro add-on provides `follow(follower, path)`.

Documentation: [pedropathing.com/docs/ivy](https://pedropathing.com/docs/ivy). Source: [github.com/Pedro-Pathing/Ivy](https://github.com/Pedro-Pathing/Ivy).

## Sloth

**What it is.** Sloth is a "hot code reload" library from the Dairy Foundation. Instead of rebuilding and reinstalling the whole Robot Controller app, it sends only our TeamCode to the robot.

**Why we use it.** A full install from Android Studio takes minutes. With Sloth a change is on the robot in seconds, which makes trying out and tuning code much quicker.

**How to use it.** Run the `deploySloth` run configuration in Android Studio, or `./gradlew :TeamCode:deploySloth` from a terminal. `TeamCode/build.gradle` applies the Sloth Gradle plugin, which adds the `deploySloth` and `removeSlothRemote` tasks.

**What to know** (from Sloth's README):
- Only classes in the `org.firstinspires.ftc.teamcode` package and its sub-packages are reloaded. That is all of our code.
- The robot picks up the new code when the running OpMode ends, so deploying while an OpMode runs is safe.
- The reloaded code stays on the robot after a restart or power cycle.
- Do a full install from Android Studio when you add or change a library, or change a build file. Code can compile and still fail to hot reload in those cases.
- Sloth 0.3.2 cannot load OnBot Java files or External Libraries on the Control Hub, and the app crashes if any are there. If the app crashes with an "Invalid name: org/..." error after a deploy, ask a mentor to remove the old OnBot Java files from the hub. (We have seen this crash on our hub.)

Panels includes Sloth's support (from `fullpanels` 1.0.16), so we don't add Sloth separately.

Source and documentation: [github.com/Dairy-Foundation/Sloth](https://github.com/Dairy-Foundation/Sloth).

## Panels

**What it is.** Panels, by Lazar, is a dashboard for FTC robots that runs in a web browser on a laptop connected to the robot's Wi-Fi.

**Why we use it.**
- **Telemetry and graphs.** Our OpModes send their telemetry to Panels as well as to the Driver Station. The graphs are how we tune the flywheels and drive gains: you can watch the target speed and the measured speed together.
- **Configurables.** A `public static` field in a class marked `@Configurable` shows up in Panels, and you can change it while the robot is running. For example `Gates.feedMs` or `CompetitionTeleOp.idleRPM`. This is how we try out values without redeploying. Changes made in Panels are lost when the app restarts, so copy the values you want to keep into the code.
- **Field view, gamepads, the Limelight's dashboard and OpMode control**, all from the laptop.

In our code, OpModes get a Panels telemetry object with `PanelsTelemetry.INSTANCE.getTelemetry()`, and build their telemetry only when `getShouldUpdateLines()` says Panels is due an update, to keep the loop fast.

**Opening Panels.** Connect the laptop to the robot's Wi-Fi and open Panels' address in a browser. We haven't confirmed the address from Panels' documentation for this guide: ask a mentor, and add it here once it's checked.

Documentation: [panels.bylazar.com](https://panels.bylazar.com/). Source: [github.com/ftcontrol/ftcontrol-panels](https://github.com/ftcontrol/ftcontrol-panels).

## Limelight 3A

**What it is.** A smart camera. It runs its own image processing (a **pipeline**) on the camera itself and sends the results, rather than the picture, to the Control Hub. It plugs into a USB port. The FTC SDK has a class for it, `Limelight3A`.

**Why we use it.** It finds the HIVE's AprilTags and tells us where they are relative to the camera, which gives us the distance and direction to the target CELL for aiming and for picking the flywheel speed. A second pipeline that we wrote in Python (`TeamCode/limelight/floor_balls.py`) finds balls on the floor for auto-collect.

**How our code uses it.** All of it is in `vision/LimelightCamera.java`. It finds the camera by name, sets how often to ask for results (`setPollRateHz`), chooses a pipeline (`pipelineSwitch`), starts it (`start`), and reads results each loop (`getLatestResult`). Pipeline 0 is AprilTags and pipeline 1 is the floor pipeline; the pipelines themselves are set up in the Limelight's web page (see "Limelight pipelines" in the [main README](../../README.md#limelight-pipelines)).

**Two Limelights.** The Control Hub only uses one Limelight at a time unless the `multilimelight` code is installed. Our match robot has one; the `multilimelight` package is there for testing two. Its own guides, including wiring and competition legality, are in [ftc-multi-limelight](https://github.com/LEdgeley/ftc-multi-limelight).

Documentation: [docs.limelightvision.io](https://docs.limelightvision.io/). Look for the Limelight 3A and FTC pages.

## goBILDA Pinpoint

A small odometry computer from goBILDA. Two unpowered "dead wheel" odometry pods roll on the floor, and the Pinpoint works out the robot's position and heading from them. It connects to the hub by I2C. The SDK includes its driver (`GoBildaPinpointDriver`) and Pedro has a localizer for it (`PinpointLocalizer`); its settings (pod offsets and directions) are in `Constants.localizerConfig`.

## JUnit and Mockito

The unit tests in `TeamCode/src/test` use JUnit 4 to run test methods and check results, and Mockito to make fake hardware (a pretend motor or Limelight) so the code can be tested without a robot. They only run on a laptop and aren't installed on the robot.

## Credits

Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic). The library descriptions were checked against each library's official documentation, linked above, on 13 December 2026.
