# Java you'll meet in this code

A beginner Java course covers variables, `if`, loops, methods and classes. Our code also uses a few features that courses often leave until later. Each one is explained here with an example from our code, so you can recognise it when you see it.

## `static`: one value shared by the whole program

A normal field belongs to one object: every `Flywheel` has its own `targetRPM`. A `static` field belongs to the class itself, so there is only one, shared by everything.

```java
public static double idleRPM = 1500;        // in CompetitionTeleOp
```

We use `public static` fields for settings, because Panels can find and change them (see `@Configurable` below). Static fields also keep their value between OpModes until the app restarts, which is how `MatchState` passes the robot's position from the Autonomous to TeleOp.

A `static` method is called on the class, not on an object: `Devices.get(...)`, `Constants.create(hardwareMap)`, `Flywheel.pollen(hardwareMap)`.

## `final`: can't be changed

```java
public static final String POLLEN_FLYWHEEL = "PollenFlywheel";   // in HardwareNames
```

`static final` makes a constant. By convention constants are written in CAPITALS. A `final` field that isn't static is set once, in the constructor, and never changed after.

## Annotations: `@Something`

An annotation is a label on a class, method or field that some other code reads.

| Annotation | Who reads it | What it does |
| --- | --- | --- |
| `@TeleOp(name = ..., group = ...)`, `@Autonomous(...)` | The FTC SDK | Lists the class as an OpMode on the Driver Station |
| `@Configurable` | Panels | Shows the class's `public static` fields in Panels, where they can be changed live |
| `@Override` | The compiler | Checks that the method really replaces one from the parent class, such as `loop()` |
| `@Tuner` | Pedro's tuning menu | Lists a tuner (see `pedro/Tuning.java`) |
| `@Test` | JUnit | Marks a unit test method |

## `enum`: a fixed list of choices

```java
public enum Alliance {
    RED,
    BLUE
}
```

A variable of type `Alliance` can only be `Alliance.RED` or `Alliance.BLUE` (or `null`). That's safer than using a number or a string, where a typo would compile. Other enums in our code: `Flywheel.Health` (`OK`, `ENCODER_FAULT`, `JAMMED`), `LimelightCamera.Mode` (`TAGS`, `FLOOR`) and `RobotState` for the LEDs.

## `null`: "there isn't one"

A variable that refers to an object can hold `null`, meaning no object. Calling a method on `null` crashes with a `NullPointerException`, so code checks first.

We use `null` on purpose for hardware that isn't plugged in or configured. `Devices.get()` returns `null` instead of crashing, and each class checks before using the device:

```java
public void feedPollen() {
    if (pollen == null) return;   // no Pollen gate servo: do nothing
    ...
}
```

## The `? :` operator (the "ternary")

A short `if`/`else` that gives a value:

```java
drive = follower != null ? new TeleOpDrive(follower) : null;
```

reads as: "if `follower` isn't null, `drive` is a new `TeleOpDrive`; otherwise it's `null`".

## Lambdas: `() -> ...`

A lambda is a small piece of code passed to a method to be run later. The part before `->` is its inputs; the part after is what it does or returns.

```java
intakeOut = RobotCommands.intakeOut(intake, () -> gamepad1.left_trigger > 0.5);
```

Here the command is given a lambda it calls every loop to ask "is the left trigger still held?". It can't just be given `true` or `false`, because the answer changes while the command runs.

A lambda with one input:

```java
collectCommand = RobotCommands.collect(collect, end -> feedback(gamepad1, collectOverRumbleMs, "Driver: collect over"));
```

`end` is the input (how the collect ended), and the code after `->` runs when the collect finishes.

## Method references: `something::method`

A shorter way to write a lambda that just calls one method:

```java
gates::feedPollen        // the same as () -> gates.feedPollen()
collect::start           // the same as () -> collect.start()
```

## Interfaces you'll see lambdas passed as

When a method takes a lambda, its parameter has one of Java's standard "functional interface" types, which say what the lambda takes and gives back:

| Type | Takes | Gives back | Example use |
| --- | --- | --- | --- |
| `Runnable` | nothing | nothing | "do this" |
| `BooleanSupplier` | nothing | `true`/`false` | "is the button held?" |
| `Supplier<T>` | nothing | a `T` | "make a new Foresight" |
| `Consumer<T>` | a `T` | nothing | "set up this motor" in `Devices.get` |
| `Function<A, B>` | an `A` | a `B` | "build a localizer from this hardware map" in `pedro/Tuning.java` |

## Generics: `<T>`

`Devices.get()` works for any kind of device:

```java
public static <T> T get(HardwareMap hardwareMap, Class<T> type, String name)
```

`T` stands for whatever type you ask for. `Devices.get(hardwareMap, Servo.class, "pollenGate")` gives back a `Servo`; with `DcMotorEx.class` it gives back a `DcMotorEx`. `List<Interface>` and `Set<String>` use the same idea: a list of `Interface` objects, a set of strings.

## Builder style: one call after another

Some objects are set up by chaining calls, each of which returns the object so the next can follow:

```java
return Command.build()
        .setStart(intake::run)
        .requiring(Requirements.INTAKE)
        .setPriority(Requirements.MANUAL);
```

This is the same as calling each method on the same object one line at a time.

## Classes inside classes

A class can be written inside another, when it only makes sense as part of it. `LaunchCommands.Launch` is a class inside `LaunchCommands`, and `Flywheel.Health` is an enum inside `Flywheel`. You refer to them with the outer class's name first.

## A class with a `private` constructor

```java
public final class HardwareNames {
    private HardwareNames() {}
```

Classes like `HardwareNames`, `Devices` and `RobotCommands` only hold static constants or static methods. Making the constructor `private` stops anyone writing `new HardwareNames()`, which would be pointless.

## `String.format`

Builds a string with numbers formatted neatly. `%.1f` means "a decimal number with 1 digit after the point", `%d` a whole number and `%s` anything as text:

```java
String.format("%s, %.1f deg off", "camera", 2.345)   // gives "camera, 2.3 deg off"
```

`telemetry.addData("Shots fired", "%d of %d", shotsFired, pollenShots)` works the same way.

## Credits

Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
