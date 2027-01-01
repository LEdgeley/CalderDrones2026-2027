# CalderDrones (FTC team 21024): robot code

Robot code for FTC team 21024, CalderDrones, for the BIOBUZZ 2026-27 season. It is Java for the FTC SDK 12, built on Pedro Pathing 3 with Ivy commands, Panels for live tuning, and a Limelight 3A for vision. The drivetrain is a custom 3-wheel Kiwi.

The code runs on the real robot and in the team's PC simulator (the BIOBUZZ sim, which is not in this repository).

The SDK's own README, with its release history, is kept at [doc/FTC_SDK_README.md](doc/FTC_SDK_README.md).

**New to the team?** Start with the [onboarding guide](TeamCode/docs/onboarding.md). It explains the project structure, the libraries we use and why, and the Java features the code relies on.

## Overview

The robot code is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. It covers:

- **Drive**: a Kiwi drivetrain driven by Pedro Pathing odometry (Pinpoint), with TeleOp drive controls and auto-collect.
- **Launchers**: two flywheels (Pollen and Nectar), each with its own feed gate, and RPM tables worked out from camera distance.
- **Vision**: a Limelight 3A on a tilt mount, finding the HIVE AprilTags to aim at and balls on the floor.
- **Commands**: Ivy commands for driving, launching, collecting and aiming, with requirements so they don't fight over the same parts.
- **OpModes**: the Competition TeleOp, test TeleOps, tuning OpModes and autonomous routines (see [OpModes](#opmodes)).
- **Sim support**: the Looping Autos are sim-only stress tests, and the BIOBUZZ sim applies its own drive values to `pedro/Constants.java` from its `vhub/sim-overrides.txt`.

Packages under `teamcode/`:

| Package | Contents |
| --- | --- |
| `commands` | Ivy commands for driving, launching and robot actions, plus their requirements and priorities |
| `drive` | `TeleOpDrive` (TeleOp drive controls and heading lock) and `CollectAssist` (auto-collect) |
| `flywheel` | `Flywheel`, velocity control for a launcher, with fault detection |
| `gates` | `Gates`, the Pollen and Nectar feed gates, each a `Gate` |
| `helpers` | `HardwareNames` (every robot configuration name), `BulkCache`, `Devices` (safe hardware lookup), `MatchState` (alliance and pose handed from auto to TeleOp, and on to a restarted TeleOp), `AutoHandover` (where the robot stopped after the auto), `SystemStatus`, `Units`, `FieldPoints` (robot to field positions), `Debounce` |
| `intake` | `Intake`, the intake motor, the two arm servos (stow / deploy) and pickup detection from the motor's speed (allowing for the battery voltage) |
| `kiwi` | `Kiwi` drivetrain and its `KiwiConfig` |
| `launch` | `Shooter` (both launchers, the gates, the camera and the aim, shared by every OpMode that shoots), RPM tables, the flight model, shooting while moving, scoring positions and shot quality |
| `leds` | `Leds` (REV Blinkin) and `RobotState` |
| `multilimelight` | Lets the Control Hub use two Limelights at once. Copied unchanged from [LEdgeley/ftc-multi-limelight](https://github.com/LEdgeley/ftc-multi-limelight): change it there and copy it across, so the two stay in sync |
| `opmodes` | `auto` (`ImprovedAuto`, `TestAuto` and the Looping Autos) and `teleop` (Competition, test and tuning OpModes) |
| `pedro` | Pedro Pathing `Constants` (drivetrain, localizer, Foresight) and `Tuning`, the tuner entry points; `pedro/procedures` holds the tuner procedures |
| `vision` | `LimelightCamera`, `HiveTarget`, `HiveAim`, `LimelightConstants`, `FloorBall`, `PoseHistory` |

Other folders: `TeamCode/limelight/floor_balls.py` is the Limelight Python pipeline for balls on the floor. `TeamCode/src/test` holds the PC unit tests.

## OpModes

Names are as they appear on the Driver Station. "Robot" means the real robot, "Sim" the PC simulator's stress tests, and "Tuning" the setup and tuning OpModes.

| Driver Station name | Group | Class | Purpose | For |
| --- | --- | --- | --- | --- |
| Competition TeleOp | TeleOp | `CompetitionTeleOp` | Match TeleOp for two drivers (driver and gunner): drive, collect, launch, aim | Robot |
| Practice TeleOp | TeleOp | `PracticeTeleOp` | Competition TeleOp with both drivers' controls on one gamepad, for practising alone | Robot, Sim |
| More Than Driving Test | TeleOp | `MoreThanDrivingTestTeleOp` | The same launching and driving on one gamepad | Robot |
| Driving Test | TeleOp | `DrivingTestTeleOp` | Drive controls only (`TeleOpDrive`) | Robot |
| Test Auto | Autonomous | `TestAuto` | Drives path 1, aims at our HIVE and fires four Pollen | Robot |
| Improved Auto | Autonomous | `ImprovedAuto` | Red only. In INIT, gamepad 1's D-pad answers questions about our partner's auto (`PartnerPlan`), which choose where we start, whether we wait for their tip, which FLOWERS we use and where we park. With none answered, it starts from Test Auto's start, shoots the preloads (or takes them round to the other CELL if a partner tips the HIVE first or is in the way), takes whatever spill is already there without waiting for it, tops up at the red wall's FLOWER, shoots at the scoring CELL from near the corner, collects four more and parks by 27 s. Never enters blue's half (`RedHalf`) | Robot |
| SIM Red 1 Looping Auto | Sim | `Red1LoopingAuto` | Sim-only stress test: loops collect and shoot with no drivers | Sim |
| SIM Red 2 Looping Auto | Sim | `Red2LoopingAuto` | As above, Red 2 station | Sim |
| SIM Blue 1 Looping Auto | Sim | `Blue1LoopingAuto` | As above, Blue 1 station | Sim |
| SIM Blue 2 Looping Auto | Sim | `Blue2LoopingAuto` | As above, Blue 2 station | Sim |
| SIM Partner Auto | Sim | `SimPartnerAuto` | A simple partner for the sim's auto tests, from doing nothing to shooting, collecting and parking | Sim |
| Purist TeleOp | Test | `PuristTeleOp` | Sticks straight to the three wheels, with no Pedro: for checking the wheels' names and directions | Robot |
| Multi Limelight Example | Vision | `MultiLimelightExample` | Shows two Limelights (`limelightFront`, `limelightBack`) on the Driver Station | Robot |
| Fly Me To The Wheel | Tuning | `FlyMeToTheWheel` | Holds one flywheel at a target RPM | Tuning |
| Flywheel Tuner | Tuning | `FlywheelTuner` | Feedforward, step and shot tests for a flywheel's gains | Tuning |
| Flywheel Characterization | Tuning | `FlywheelCharacterization` | Runs one launcher and logs each launch it detects, to line up with slow-motion video | Tuning |
| Odometry Characterization | Tuning | `OdometryCharacterization` | Drives itself through a set of manoeuvres and logs the odometry, to compare with a video from above. The filming guide and script are in the sim's repository, `Tools/odometry` | Tuning |
| LED Strobe | Tuning | `LedStrobe` | Flashes a Blinkin strobe pattern, for measuring a camera's rolling-shutter readout | Tuning |

The Looping Autos share their code in `LoopingAuto`, and each station's class only sets its alliance and starting spot.

The Pedro tuners are registered with `@Tuner` in `pedro/Tuning.java`, so they appear in the tuning menu rather than the Driver Station list: **Kiwi Tuner**, **Pinpoint Tuner**, **Foresight Tuner** and **Tests**. Other tuner procedures exist in `pedro/procedures` (OTOS, OctoQuad, three-wheel, two-wheel, mecanum and the three-wheel IMU), but they are not registered in `Tuning.java`.

## Robot configuration names

Each name below must match the robot configuration exactly. They are all defined in `helpers/HardwareNames.java`. Most parts check for their devices at INIT and disable only themselves if one is missing. Missing devices are listed on telemetry as `... DISABLED: "name" not found` (see `helpers/Devices.java` and `helpers/SystemStatus.java`). The rest of the robot keeps running.

| Name | Device type | Notes | If missing |
| --- | --- | --- | --- |
| `MotorA` | DC motor | Kiwi wheel A, the rear wheel that drives left and right. Reversed in `pedro/Constants.java` | Drive is disabled |
| `MotorB` | DC motor | Kiwi wheel B, front left. Reversed | Drive is disabled |
| `MotorC` | DC motor | Kiwi wheel C, front right. Reversed | Drive is disabled |
| `pinpoint` | GoBilda Pinpoint odometry computer (Pedro `PinpointLocalizer`) | Localizer for the Pedro follower. Set as `c.name` in the ROBOT set in `pedro/Constants.java`: check it matches your configuration | Drive is disabled |
| `PollenFlywheel` | DC motor (`DcMotorEx`) | Pollen launcher's motor, direction reversed. Its speed comes from a REV Through Bore encoder on the flywheel shaft, plugged into this motor's encoder port (`Flywheel.pollenEncoderReversed`) | Pollen launcher is disabled: reads 0 RPM and is never ready |
| `NectarFlywheel` | DC motor (`DcMotorEx`) | Nectar launcher's motor, direction forward. Through Bore as for Pollen. Its direction (`Flywheel.nectarEncoderReversed`) hasn't been checked on the robot yet. Nectar uses Pollen's tuned gains until the launcher redesign | Nectar launcher is disabled, as above |
| `pollenGate` | Servo | Pollen feed gate. Open for `Gates.feedMs` per ball, at `Gates.pollenOpenPosition` / `pollenClosedPosition` | Pollen gate is disabled and never opens |
| `nectarGate` | Servo | Nectar feed gate, at `Gates.nectarOpenPosition` / `nectarClosedPosition` | Nectar gate is disabled and never opens |
| `IntakeMotor` | DC motor (`DcMotorEx`) with its encoder plugged in | Drives both intake wheels. Direction, powers and the pickup settings in `Intake` are placeholders until tuned on the robot | Motor parts do nothing and no pickup is ever reported |
| `IntakeServoLeft` | Servo | Left intake arm. Stowed at an auto's INIT or a TeleOp's START, deployed only after START (`Intake.leftStowedPosition` / `leftDeployedPosition`, placeholders) | That arm doesn't move |
| `IntakeServoRight` | Servo | Right intake arm (`Intake.rightStowedPosition` / `rightDeployedPosition`, placeholders) | That arm doesn't move |
| `limelight` | Limelight 3A (`Limelight3A`) | Vision. Pipeline 0 is AprilTags and pipeline 1 is the floor pipeline | Vision is disabled: no tags are seen, and the aim and the flywheels go by odometry |
| `cameraTilt` | Servo | Swings the Limelight between shooting and intake pitch | Camera stays at the shooting pitch and FLOOR mode is unavailable |
| `blinkin` | REV Blinkin LED Driver | Plugged into a servo port, and configured as "REV Blinkin LED Driver". The strip length (78 LEDs) is stored on the Blinkin itself | LEDs are disabled and the calls do nothing |

The hub is found with `hardwareMap.getAll(LynxModule.class)` for bulk reads, so it has no name to configure.

Tuners ask for some names at run time, with these defaults: `PollenFlywheel` (Fly Me To The Wheel and Flywheel Tuner, both set in Panels), `motorA`, `motorB` and `motorC` (Kiwi Tuner), `imu` (the IMU tuners), `pinpoint` (Pinpoint Tuner) and `otos` (OTOS Tuner).

## Controls

### Competition TeleOp

Gamepad 1 is the driver and gamepad 2 the gunner. The gunner's R1 takes over from a queued launch, and their R2 and L2 do nothing while it's held.

| Driver (gamepad 1) | Action |
| --- | --- |
| Left stick | Drive |
| Right stick | Turn (more than a light touch cancels the gunner's aim: `TeleOpDrive.aimCancelTurn`) |
| L1 / R1 held | Crawl / sprint (otherwise walk) |
| Circle | Toggle field-centric and robot-centric. Field-centric forward is away from our alliance's wall |
| Cross | Auto-collect the nearest Pollen or Nectar of ours. To cancel, press again, or let go of the sticks and then move one. Also lowers the camera |
| R2 | Intake deploy (arms out, wheels pulling in) or stow (arms in, motor off). During an auto-collect it sets which of these happens when the collect is over |
| L2 | Reject a ball: run the wheels outwards for `Intake.rejectSeconds`, then stow. Ends an auto-collect |
| Options held (0.5 s) | Re-zero the field heading |
| Triangle | Cancel everything |

| Gunner (gamepad 2) | Action |
| --- | --- |
| R2 / L2 | Launch Pollen / Nectar. The launch is queued until the launcher is ready and the camera confirms that the CELL is up. Press again for another ball: up to four wait their turn (`LaunchCommands.maxWaiting`). They're cancelled, with a long rumble, if the camera sees that the CELL is down or the HIVE is tipping, or can't confirm the CELL is up for 3 s (`LaunchCommands.maxUnsureSeconds`) |
| R1 held | Fire everything. Pauses while the CELL isn't confirmed up |
| L1 held | Shoot even if the camera can't confirm that the CELL is up, for example if another robot is blocking its view |
| Square | Auto-aim on or off. Launches wait for the aim lock when auto-aim is on. If no tags are seen for 0.75 s, it locks on odometry's heading. It allows for the robot's movement, so you can shoot while driving steadily. A launch on the move waits until both balls have at least a 90% chance of scoring (`MovingShot.minChance` in Panels), so if it doesn't go, slow down or stop. `MovingShot.enabled` turns it off |
| D-pad up / down | Camera to shooting / collecting position |
| Triangle | Cancel the queued launches, and retry a launcher with a fault. A jam cuts its power, and a dead encoder runs it open loop, until it's retried; telemetry shows the fault and the LEDs flash violet |

The LEDs show how good the robot's position is for scoring: steady once the camera confirms that the CELL is up, and blinking before then. They're red if the CELL is down, or if the aim has locked and the camera still can't see that it's up.

Which CELL is up comes from the HIVE's tilt, worked out from all of its AprilTags in view (`HiveTracker`). The Limelight has to send the tags' corners for that. Without them it uses each tag's own 3D pose, which is less reliable. If the Limelight is missing from the configuration, launches aren't held back.

INIT:

- Nothing on the robot moves, as nothing may between AUTO and TELEOP (rule G403). If the auto ended with the intake out, the camera down or a gate open, they go back at START.
- D-pad left / right on either gamepad picks red or blue. If an auto has run since the app started, its alliance is used.
- The start pose is where the robot stopped after the last auto. The auto saves its pose as it ends (`MatchState`), and INIT waits up to 1.5 s for the robot to stop, then reads the Pinpoint, which tracks the coasting between OpModes (`AutoHandover`). If the Pinpoint's pose is more than 36 in from the saved one, the saved one is used. If no auto has run, the default pose is used. Triangle on either gamepad switches between the auto's pose and the default; telemetry shows how old it is. With no press the auto's pose is used, unless it's older than `MatchState.maxAgeSeconds` (180 s).
- After an auto, TeleOp keeps the saved pose up to date, so if it's restarted during the match it starts from where the robot is. With no auto before it, each run starts from the default pose.
- The flywheels idle at `idleRPM` (2500) unless a launch, Fire All or aim is active.

### Practice TeleOp

Competition TeleOp for one driver: the same code, settings and rules, with everything on gamepad 1. INIT is the same too.

| Button | Action |
| --- | --- |
| Left / right stick | Drive / turn (turning cancels the aim) |
| Square | Auto-aim on or off |
| R2 / L2 | Launch Pollen / Nectar, queued until ready. Press again for another ball. Triangle cancels them |
| Cross | Auto-collect. To cancel, press again, or let go of the sticks and then move one |
| L1 / R1 held, auto-aim off | Crawl / sprint |
| L1 / R1 held, auto-aim on | Shoot even if the camera can't confirm that the CELL is up / fire everything |
| D-pad left / right | Intake deploy or stow / reject a ball |
| D-pad up / down | Camera to shooting / collecting position |
| Circle | Toggle field-centric and robot-centric |
| Options held (0.5 s) | Re-zero the field heading |
| Triangle | Cancel everything, and retry a launcher with a fault |

A bumper keeps the job it had when it was pressed until it's let go, so turning the aim on during a sprint doesn't fire everything.

### More Than Driving Test

One gamepad. Drive controls are the same as `TeleOpDrive`'s (heading lock, circle for robot/field-centric, bumpers for slow and sprint), plus:

| Button | Action |
| --- | --- |
| Square | Auto-aim at our HIVE until the right stick is turned |
| Cross | Collect the nearest Pollen or Nectar of ours. To cancel, press again, or let go of the sticks and then move one |
| Right trigger | Feed a Pollen (only when its flywheel is at speed) |
| Left trigger | Feed a Nectar (only when its flywheel is at speed) |

The flywheels always run, at the RPM for the camera's distance to the CELL, or for odometry's distance when no tags are in view. The LEDs show how good the robot's position is for scoring. Which HIVE to aim at (red or blue) is set in Panels.

## Setup

### Building and deploying

1. Open the project in Android Studio and let Gradle sync.
2. Connect the Robot Controller phone or Control Hub.
3. Build and run the `TeamCode` module on it with Android Studio's Run button.

Fast deploy with Sloth: the `deploySloth` run configuration (`.run/deploySloth.run.xml`) runs the Gradle task `:TeamCode:deploySloth`. `TeamCode/build.gradle` applies the Sloth load plugin (`dev.frozenmilk:Load`), which adds the `deploySloth` and `removeSlothRemote` tasks. From a shell:

```bash
./gradlew :TeamCode:deploySloth
```

The project uses Java 17.

### Panels

Panels is the live dashboard for the robot. Values marked `@Configurable` in the code (for example `CompetitionTeleOp.alliance` or `Gates.feedMs`) can be changed in Panels and take effect without rebuilding. Telemetry and graphs also show in Panels. Tune values there, then copy the final values into the code.

### Drive constants and the sim

`pedro/Constants.java` holds the real robot's drive constants. The Pinpoint and Foresight values were tuned on the robot in November 2026, and `Constants.foresightTuned` is true, so the TeleOp heading lock uses Foresight. Set it to false (and the heading lock falls back to PID) if the Foresight gains no longer suit the robot.

The BIOBUZZ sim ([LEdgeley/BioBuzzSim](https://github.com/LEdgeley/BioBuzzSim)) keeps its own values out of TeamCode: its `vhub/sim-overrides.txt` sets them on `Constants`' public static fields by name, for example `Constants.foresightTuned = true`. Keep the names `drivetrainConfig`, `localizerConfig`, `foresightConfig` and `foresightTuned` as they are; `ConstantsTest` fails if one is renamed or made final.

### Limelight pipelines

The Limelight needs two pipelines, set up on its web page:

- **Pipeline 0** (`LimelightConstants.aprilTagPipeline`): AprilTags, family 36h11, tag size 82.5 mm.
- **Pipeline 1** (`LimelightConstants.floorPipeline`): the Python pipeline. Paste in `TeamCode/limelight/floor_balls.py`. Its HSV ranges are placeholders to tune under field-like lighting, and its `CAMERA_UP`, `CAMERA_PITCH` and `VERTICAL_FOV` must match `LimelightConstants`. Paste it in again whenever it changes. `python test_floor_balls.py`, in the same folder, tests it on a computer with drawn images.

### Unit tests

The PC unit tests are in `TeamCode/src/test` and use JUnit 4 and Mockito. They run on the PC, not on the robot.

From Android Studio, run the `testDebugUnitTest` task for the `TeamCode` module from the Gradle tool window, or run a test class from `TeamCode/src/test` directly. GitHub runs them, and builds the app, on every pull request (`.github/workflows/tests.yml`).

From a shell, Gradle needs `JAVA_HOME` set to Android Studio's JBR, and this machine needs `JAVA_TOOL_OPTIONS` as well. In Git Bash:

```bash
JAVA_HOME="/c/Program Files/Android/Android Studio/jbr" JAVA_TOOL_OPTIONS=-Djdk.net.unixdomain.tmpdir=C:/Users/Public ./gradlew :TeamCode:testDebugUnitTest
```

In PowerShell:

```powershell
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
$env:JAVA_TOOL_OPTIONS = "-Djdk.net.unixdomain.tmpdir=C:\Users\Public"
.\gradlew :TeamCode:testDebugUnitTest
```

Change the JBR path if Android Studio is installed somewhere else. If Gradle says it `could not open ... jvm.cfg`, the path is wrong: an Android Studio update can install to a new folder such as `C:\Program Files\Android\Android Studio1`, leaving an incomplete old one behind.

## More

The SDK's own README, with its release history, is at [doc/FTC_SDK_README.md](doc/FTC_SDK_README.md).
