# Project structure

How the code is laid out, what an OpMode is, and how one pass of the robot's loop runs. Start with [onboarding](onboarding.md) if you haven't yet.

## The top-level folders

| Folder | What it is | Do we edit it? |
| --- | --- | --- |
| `FtcRobotController/` | The FTC SDK's Robot Controller app, from FIRST. | No. It is replaced when we update the SDK. |
| `TeamCode/` | Our code. Everything the team writes goes here. | Yes. |
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | Our Java code (called `teamcode/` below). | Yes. |
| `TeamCode/src/test/` | Unit tests that run on a laptop, not the robot. | Yes. |
| `TeamCode/limelight/` | `floor_balls.py`, the Python pipeline that runs on the Limelight to find balls on the floor. | Yes. |
| `TeamCode/docs/` | These guides, and design notes. | Yes. |
| `build.gradle`, `build.common.gradle`, `build.dependencies.gradle`, `TeamCode/build.gradle` | Gradle build files: which SDK and library versions to download, and how to build. Library versions are in `build.dependencies.gradle`. | Rarely, and only with a mentor. |
| `doc/` | The FTC SDK's own README and legal notes. | No. |

## Packages in `teamcode/`

A Java package is a folder of related classes. Ours are grouped by robot part.

| Package | What's in it | Classes to read first |
| --- | --- | --- |
| `opmodes/teleop` | The OpModes the drivers run, plus test and tuning OpModes | `CompetitionTeleOp` |
| `opmodes/auto` | Autonomous OpModes | `TestAuto` |
| `pedro` | Pedro Pathing set-up: the drive constants and the tuners | `Constants`, `Tuning` |
| `kiwi` | Our three-wheel Kiwi drivetrain, written to plug into Pedro | `Kiwi` |
| `drive` | TeleOp driving (sticks, heading lock, field-centric) and auto-collect | `TeleOpDrive` |
| `commands` | Ivy commands: driving, launching, collecting, the intake and the camera | `RobotCommands`, `Requirements` |
| `flywheel` | Speed control for one flywheel launcher | `Flywheel` |
| `gates` | The servo gates that feed one ball at a time into each launcher | `Gates` |
| `intake` | The intake motor | `Intake` |
| `launch` | Choosing the flywheel speed for a distance, and grading shooting positions | `RpmTable` |
| `vision` | The Limelight: finding the HIVE target and balls on the floor, and aiming | `LimelightCamera`, `HiveAim` |
| `leds` | The LED strip | `Leds`, `RobotState` |
| `helpers` | Small shared tools: device names, safe device lookup, bulk reads, units | `HardwareNames`, `Devices` |
| `multilimelight` | Lets the Control Hub use more than one Limelight. A copy of the team's [ftc-multi-limelight](https://github.com/LEdgeley/ftc-multi-limelight) library | `MultiLimelight` |

The `multilimelight` files are copied unchanged from that library. If you need to change them, change the library and copy the files across again, so the two stay the same. Our match robot has one Limelight, so this code does nothing on it: it only acts when a second Limelight is plugged in.

`pedro/procedures` holds the tuner procedures. Most came with Pedro's Quickstart; only the ones listed in `pedro/Tuning.java` are used.

## What an OpMode is

An **OpMode** is a program you can pick and run from the Driver Station. Each one is a class marked with `@TeleOp` or `@Autonomous`; the SDK finds these marks and lists the OpModes on the Driver Station:

```java
@TeleOp(name = "Competition TeleOp", group = "TeleOp")
public class CompetitionTeleOp extends OpMode {
```

The SDK has two styles of OpMode, and we use both.

**`OpMode`** (iterative): the SDK calls your methods for you.

| Method | When the SDK calls it |
| --- | --- |
| `init()` | Once, when the driver presses INIT. Find the hardware and set things up. |
| `init_loop()` | Over and over, between INIT and START. We use it to pick the alliance. |
| `start()` | Once, when the driver presses START. |
| `loop()` | Over and over until STOP. Each call must be quick: read the sensors, decide, set the motors, return. Never wait or sleep in `loop()`. |
| `stop()` | Once, at STOP. Turn things off. |

`CompetitionTeleOp`, `MoreThanDrivingTestTeleOp` and the tuning OpModes are this kind.

**`LinearOpMode`**: you write `runOpMode()` yourself, top to bottom, with `waitForStart()` and a `while (opModeIsActive())` loop. `TestAuto` and `LoopingAuto` are this kind.

The full list of our OpModes, with what each is for, is in the [main README](../../README.md#opmodes).

## How one loop of Competition TeleOp runs

Most of the robot's behaviour comes from `loop()` being called over and over, many times a second. Here is what `CompetitionTeleOp.loop()` does each time, in order:

1. `bulkCache.clear()`: forget last loop's sensor readings, so this loop reads fresh ones (see "Bulk reads" below).
2. `camera.findTarget()`: ask the Limelight where the HIVE target is.
3. `gates.update()`: close any feed gate that has been open long enough.
4. `follower.update()`: Pedro works out where the robot is now from the Pinpoint.
5. Work out the shooting position's quality (for the LEDs), the aim heading, and any balls on the floor for auto-collect; read the driver's sticks.
6. `rules()`: read the buttons, and start or cancel commands (launch, aim, collect, intake, camera).
7. `setFlywheels(pose)`: set each flywheel's target speed from the distance to the target.
8. `Scheduler.execute()`: run one step of every Ivy command that is running.
9. `mixer.flush()`: send one combined drive command to the wheels.
10. Update the gamepad light bars and, when Panels is due, the telemetry.

Each step is short and none of them waits. Anything that takes time, like "wait until the flywheel is at speed, then feed a ball", is an Ivy command that checks once per loop whether it can carry on. See [Ivy](dependencies.md#ivy).

## Patterns you'll see everywhere

**One class per robot part.** `Flywheel`, `Gates`, `Intake`, `Leds` and `LimelightCamera` each own their hardware. The OpMode creates them in `init()` and calls them in `loop()`. The OpMode never talks to the motors directly.

**`update()` every loop.** Parts that have timers or filters (`Gates`, `Leds`, `Flywheel.runToRPM`) need calling once per loop.

**Missing hardware doesn't crash the OpMode.** `Devices.get()` returns `null` instead of throwing when a device isn't in the robot configuration, and that part of the robot turns itself off. At INIT, the Driver Station lists what is disabled. This lets you test the drive with the launchers unplugged.

**Every configuration name is in `helpers/HardwareNames.java`.** If a device shows as missing, compare its name there with the robot configuration on the Driver Station. Capital letters matter.

**Settings you can change live are `public static` fields in an `@Configurable` class.** Panels shows them, and you can change them while the robot runs. Copy the values you settle on back into the code, because Panels changes are lost when the app restarts. See [Panels](dependencies.md#panels).

**Bulk reads.** Asking the hub for a sensor value takes a few milliseconds. `BulkCache` reads every motor encoder on a hub in one go at the start of the loop, so later reads in the same loop are free. Some things aren't in the bulk read (the Pinpoint, battery voltage, motor current), so the code reads those only when it needs to.

**Units.** Pedro works in inches; the camera and the launch maths work in metres. `helpers/Units.java` converts between them.

## The simulator

The team's BIOBUZZ simulator ([LEdgeley/BioBuzzSim](https://github.com/LEdgeley/BioBuzzSim)) runs this TeamCode, from the `master` branch, against a simulated robot and field. The "SIM ... Looping Auto" OpModes exist only for it.

The sim changes some values when it runs, by name, from its file `vhub/sim-overrides.txt`: for example `Constants.foresightTuned` and the `pollenLauncher` and `nectarLauncher` fields in the match OpModes. If you rename one of those fields, the sim breaks without any compile error. `ConstantsTest` checks the `Constants` ones.

## Credits

Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
