package org.firstinspires.ftc.teamcode.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.helpers.Battery;
import org.firstinspires.ftc.teamcode.helpers.Devices;
import org.firstinspires.ftc.teamcode.helpers.HardwareNames;

import java.util.function.DoubleSupplier;

/**
 * The intake: two wheels that spin around a nearly vertical axis, both driven by one motor
 * (IntakeMotor). The wheels sit on sprung arms, and two servos (IntakeServoLeft and
 * IntakeServoRight) swing the arms between two positions:
 *
 *  STOWED    Arms tucked into the robot, so it fits in the sizing cube. Motor stopped.
 *  DEPLOYED  Arms out, ready to pull in Pollen and Nectar. Motor running inwards.
 *  REJECTING Arms out, motor running outwards to push a ball back out.
 *
 * deploy(), stow() and reject() move between them. Stowing always stops the motor, and deploying
 * always starts it.
 *
 * Init rule: creating an Intake stows the arms, and the intake stays stowed until the OpMode calls
 * allowDeploy() once it has started. Until then deploy() and reject() do nothing. So call
 * allowDeploy() in start() (or after waitForStart() in a LinearOpMode), never in init().
 * A TeleOp's INIT comes between AUTO and TELEOP, when nothing on the robot may move (rule G403), so
 * forTeleOp() leaves the arms where the auto left them, and allowDeploy() stows them.
 *
 * Pickup detection: the motor runs at a fixed power, so while the wheels spin freely its speed is
 * steady. When the wheels grab a ball they slow down for a moment. update() keeps a slow average
 * of the free-running speed (the baseline) and reports a pickup when the speed stays more than
 * pickupDropPercent below it for pickupHoldMs. The first startupIgnoreMs after deploying are
 * ignored while the motor speeds up. The speed comes from the motor's encoder, which is part of
 * the bulk read, so this doesn't slow the loop down.
 * The motor also slows down and speeds up with the battery. The battery sags while the robot drives
 * and recovers as it brakes for a ball, just when the ball slows the wheels, which would hide part of
 * the dip. So the speeds compared are corrected to what they'd be on a 12 V battery
 * (speed x 12 / battery voltage).
 * ALL THE PICKUP NUMBERS ARE GUESSES and need tuning on the robot: watch "Intake RPM" and
 * "Intake Baseline RPM" on telemetry as a ball goes in, and set pickupDropPercent between the dip
 * you see with a ball and the wobble you see without one.
 *
 * If the motor isn't in the configuration, the motor parts do nothing and no pickup is ever
 * reported. If a servo is missing, that arm just doesn't move. Either way missingDevices() says so.
 */
@Configurable
public class Intake {
    public enum State { STOWED, DEPLOYED, REJECTING }

    // ---------------- Motor ----------------

    /** Which way the motor turns for positive power (positive power pulls balls in). PLACEHOLDER. */
    public static DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
    /** Motor power while pulling balls in, 0 to 1. */
    public static double inPower = 1.0;
    /** Motor power while pushing a ball out, 0 to 1 (the code makes it run backwards). */
    public static double rejectPower = 1.0;
    /** How long reject() runs the motor outwards before the intake stows (used by RobotCommands.rejectBall). */
    public static double rejectSeconds = 0.5;

    // ---------------- Servos ----------------
    // Each servo has its own positions, because mirrored servos usually need different values.
    // PLACEHOLDERS: find the real ones with the servos on the robot.

    public static double leftStowedPosition = 0.0;
    public static double leftDeployedPosition = 1.0;
    public static double rightStowedPosition = 1.0;
    public static double rightDeployedPosition = 0.0;

    // ---------------- Pickup detection (all need tuning) ----------------

    /**
     * Encoder counts for one turn of the motor's output shaft. 28 is one turn of a goBILDA or REV
     * motor itself, before its gearbox: for the output shaft, multiply 28 by the gearbox ratio.
     * This only changes the RPM shown on telemetry. The pickup test uses a percentage, so it works
     * even if this is wrong.
     */
    public static double countsPerRev = 28.0;
    /** A pickup is the speed this many percent below the free-running baseline... */
    public static double pickupDropPercent = 15.0;
    /** ...for at least this long. */
    public static double pickupHoldMs = 40;
    /** The speed is ignored for this long after deploying, while the motor speeds up. */
    public static double startupIgnoreMs = 300;
    /** How quickly the baseline follows the free-running speed, in seconds. Bigger is slower. */
    public static double baselineTimeConstantSeconds = 0.3;

    /** Speeds are corrected to this battery voltage. */
    private static final double NOMINAL_VOLTAGE = 12.0;

    private final DcMotorEx motor;          // null when missing
    private final Servo leftServo;          // null when missing
    private final Servo rightServo;         // null when missing
    private final Battery battery;
    private final DoubleSupplier clock;     // seconds; tests use a fake clock

    private State state = State.STOWED;
    private boolean deployAllowed = false;
    private boolean armsSet;                // false until START in a TeleOp: nothing has moved them yet

    // Pickup detection
    private double deployedAt = 0;          // clock time of the last deploy()
    private double lastUpdateAt = 0;        // clock time of the last update()
    private double dipStartedAt = 0;        // clock time the current dip began
    private boolean dipping = false;
    private boolean pickedUp = false;
    private boolean dipCounted = false;     // the current dip has been counted as a pickup
    private int pickups = 0;                // since the OpMode began
    private double rpm = 0;                 // corrected for the battery, like baselineRpm
    private double baselineRpm = Double.NaN;  // NaN until the first reading after startup

    /** For an auto: stows the arms now, in INIT, so the robot starts inside its size limit. */
    public Intake(HardwareMap hardwareMap) {
        this(hardwareMap, () -> System.nanoTime() * 1e-9, Battery.of(hardwareMap), true);
    }

    /** For a TeleOp: the arms don't move until allowDeploy(), at START, stows them. */
    public static Intake forTeleOp(HardwareMap hardwareMap) {
        return new Intake(hardwareMap, () -> System.nanoTime() * 1e-9, Battery.of(hardwareMap), false);
    }

    /** For tests: takes the clock, in seconds. */
    Intake(HardwareMap hardwareMap, DoubleSupplier clock) {
        this(hardwareMap, clock, new Battery(hardwareMap, () -> Math.round(clock.getAsDouble() * 1e9)), true);
    }

    private Intake(HardwareMap hardwareMap, DoubleSupplier clock, Battery battery, boolean stowNow) {
        this.battery = battery;
        this.clock = clock;
        motor = Devices.get(hardwareMap, DcMotorEx.class, HardwareNames.INTAKE_MOTOR, m -> {
            m.setDirection(direction);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // plain power; the encoder still counts
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        });
        // A servo has no power, so doesn't move, until its OpMode first sets its position
        armsSet = stowNow;
        leftServo = Devices.get(hardwareMap, Servo.class, HardwareNames.INTAKE_SERVO_LEFT,
                s -> { if (stowNow) s.setPosition(leftStowedPosition); });
        rightServo = Devices.get(hardwareMap, Servo.class, HardwareNames.INTAKE_SERVO_RIGHT,
                s -> { if (stowNow) s.setPosition(rightStowedPosition); });
    }

    /** Names of missing intake devices in quotes, or "" if all three were found. */
    public String missingDevices() {
        return Devices.join(
                Devices.missing(motor, HardwareNames.INTAKE_MOTOR),
                Devices.missing(leftServo, HardwareNames.INTAKE_SERVO_LEFT),
                Devices.missing(rightServo, HardwareNames.INTAKE_SERVO_RIGHT));
    }

    /** Call once the OpMode has started (not in INIT). Until then the arms don't deploy; a TeleOp's are stowed now. */
    public void allowDeploy() {
        deployAllowed = true;
        if (!armsSet) setArms(false);
    }

    /** Swing the arms out and run the motor inwards. Clears any earlier pickup. */
    public void deploy() {
        if (!deployAllowed) return;
        if (state != State.DEPLOYED) {
            setArms(true);
            setMotorPower(inPower);
            state = State.DEPLOYED;
        }
        // Start the pickup detection afresh
        deployedAt = clock.getAsDouble();
        lastUpdateAt = deployedAt;
        baselineRpm = Double.NaN;
        dipping = false;
        pickedUp = false;
    }

    /** Tuck the arms in and stop the motor. */
    public void stow() {
        if (state == State.STOWED) return;
        setMotorPower(0);
        setArms(false);
        state = State.STOWED;
    }

    /**
     * Run the motor outwards to push a ball back out, with the arms out. It carries on until
     * deploy() or stow(): RobotCommands.rejectBall does this for rejectSeconds, then stows.
     */
    public void reject() {
        if (!deployAllowed || state == State.REJECTING) return;
        setArms(true);
        setMotorPower(-rejectPower);
        state = State.REJECTING;
    }

    public State getState() {
        return state;
    }

    /** Arms out, whether pulling in or rejecting. */
    public boolean isDeployed() {
        return state != State.STOWED;
    }

    public boolean isRejecting() {
        return state == State.REJECTING;
    }

    /** Call every loop while deployed: watches the motor's speed for a pickup. */
    public void update() {
        if (state != State.DEPLOYED || motor == null) return;
        double now = clock.getAsDouble();
        double dt = now - lastUpdateAt;
        lastUpdateAt = now;
        rpm = motor.getVelocity() / countsPerRev * 60.0 * voltageCorrection();
        if ((now - deployedAt) * 1000 < startupIgnoreMs) return;

        // The first reading after startup becomes the baseline
        if (Double.isNaN(baselineRpm)) {
            baselineRpm = rpm;
            return;
        }

        double dipLimit = baselineRpm * (1 - pickupDropPercent / 100);
        if (rpm < dipLimit) {
            if (!dipping) {
                dipping = true;
                dipCounted = false;
                dipStartedAt = now;
            }
            if (!dipCounted && (now - dipStartedAt) * 1000 >= pickupHoldMs) {
                pickedUp = true;
                dipCounted = true;
                pickups++;
            }
        } else {
            dipping = false;
            // Only follow the speed while the wheels spin freely, so a dip doesn't drag the baseline down
            double alpha = dt / (baselineTimeConstantSeconds + dt);
            baselineRpm += alpha * (rpm - baselineRpm);
        }
    }

    /** Whether a ball has been picked up since the last deploy(). */
    public boolean hasPickedUp() {
        return pickedUp;
    }

    /**
     * How many balls have been picked up since the OpMode began. deploy() doesn't reset it, so compare
     * it with an earlier value. Two balls that go in together make one dip, and count as one.
     */
    public int pickupCount() {
        return pickups;
    }

    /** The motor's speed at the last update(), corrected to a 12 V battery. */
    public double getRpm() {
        return rpm;
    }

    /** The free-running speed the pickup test compares against, corrected the same way (NaN just after deploying). */
    public double getBaselineRpm() {
        return baselineRpm;
    }

    /**
     * What to multiply a speed by to get the speed on a NOMINAL_VOLTAGE battery, as the motor's
     * free-running speed goes up and down with the voltage. 1 with no battery reading.
     */
    private double voltageCorrection() {
        double voltage = battery.volts();
        return voltage > 1 ? NOMINAL_VOLTAGE / voltage : 1.0;
    }

    private void setArms(boolean deployed) {
        armsSet = true;
        if (leftServo != null) leftServo.setPosition(deployed ? leftDeployedPosition : leftStowedPosition);
        if (rightServo != null) rightServo.setPosition(deployed ? rightDeployedPosition : rightStowedPosition);
    }

    private void setMotorPower(double power) {
        if (motor != null) motor.setPower(power);
    }
}
