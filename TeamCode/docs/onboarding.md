# Welcome to the CalderDrones code

This is the place to start if you are new to the team's robot code. It assumes you know a little Java (variables, `if`, loops, methods, classes) but not much more. You don't need to read every file to get going: read these guides in order, then pick one small part of the robot and read its code.

1. **This page**: the tools, getting the code, building it and putting it on the robot.
2. **[Project structure](project-structure.md)**: what is in each folder and package, what an OpMode is, and how one loop of the robot's code runs.
3. **[Dependencies](dependencies.md)**: the libraries we build on (Pedro Pathing, Ivy, Sloth, Panels, the Limelight) and why we use each one.
4. **[Java you'll meet in this code](java-in-this-code.md)**: the Java features our code uses that a beginner course may not have covered, such as `static`, lambdas (`() -> ...`) and `null`.

The [main README](../../README.md) is the reference: every OpMode, every robot configuration name and every gamepad control is listed there.

## The robot, in one paragraph

Our BIOBUZZ robot drives on three omni wheels set 120 degrees apart (a **Kiwi** drivetrain). A goBILDA **Pinpoint** odometry computer tracks where the robot is on the field. It has two flywheel launchers, **Pollen** and **Nectar**, each with a servo **gate** that lets one ball through at a time, and an **intake** that pulls balls in. A **Limelight 3A** camera on a tilting mount looks up at the HIVE's AprilTags to aim and judge distance, or down at the floor to find balls. A strip of LEDs driven by a REV **Blinkin** shows the drivers how good a shooting position the robot is in.

## Tools you need

| Tool | What it's for |
| --- | --- |
| Android Studio | Editing, building and installing the code. The code is an Android app (the FTC Robot Controller) with our code added. |
| Git, and access to the GitHub repository | Getting the code and sharing your changes. Ask a mentor to add you to `LEdgeley/CalderDrones2026-2027`. |
| A laptop that can join the robot's Wi-Fi | For installing code without a cable, and for opening Panels (see [Dependencies](dependencies.md#panels)). |

The project builds with Java 17, which Android Studio includes (its "JBR"), so you don't need to install Java yourself.

## Getting the code

1. In Android Studio choose **File > New > Project from Version Control** and paste the repository's address, or clone it with Git and open the folder.
2. Let Gradle sync. The first sync downloads the FTC SDK and the libraries, so it takes a few minutes.
3. Make a branch for your work (Git menu > New Branch). Don't work directly on `master`: the team's PC simulator runs the code from `master`, so a broken `master` breaks the sim for everyone.

## Building and putting the code on the robot

There are two ways to install code on the Control Hub.

**A full install** with Android Studio's green Run button (the `TeamCode` run configuration). It builds the whole Robot Controller app and installs it. It is slow, but it always works. Do a full install the first time, and whenever you change `build.gradle` or `build.dependencies.gradle`.

**A fast install with Sloth**: choose the `deploySloth` run configuration and press Run. It sends only our TeamCode classes, and the robot picks them up when the current OpMode ends. Use it for everyday changes. See [Sloth](dependencies.md#sloth) for what it can't reload.

Either way, the laptop must be connected to the Control Hub: by USB cable, or over the robot's Wi-Fi with `adb connect` (ask a mentor how this is set up on the team's laptops).

## Running the unit tests

The tests in `TeamCode/src/test` check the maths (the Kiwi wheel powers, the launch model, the aim, the flywheel's controller and fault checks) on your laptop, with no robot. Run them before you push a change.

In Android Studio: open the Gradle tool window, then **TeamCode > Tasks > verification > testDebugUnitTest**. Or right-click a test file and choose Run.

From a terminal, see "Unit tests" in the [main README](../../README.md#unit-tests).

## Making a change safely

1. Read the class you want to change, and the comment at the top of it. Most classes explain what they do and what calls them.
2. Make a small change on your branch.
3. Build it and run the unit tests.
4. Try it on the robot (or in the simulator) with the OpMode that uses it.
5. Commit with a message that says what you changed and why, push your branch, and ask for a review.

Values that the robot was tuned with (gains in `pedro/Constants.java`, the flywheel gains in `flywheel/Flywheel.java`) were measured on the real robot. Don't change them without re-running the tuner that produced them.

## Credits

These guides were written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic). Claude wrote the text from the team's code and the libraries' official documentation.
