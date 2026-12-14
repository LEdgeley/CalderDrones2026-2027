package org.firstinspires.ftc.teamcode.helpers;

/**
 * Every device name the code looks up in the robot configuration, in one place.
 *
 * The robot configuration is set up on the Driver Station (Configure Robot). Each device there
 * has a name, and the code finds the device by that name with hardwareMap.get(). The two must
 * match exactly, including capital letters. If they don't, that part of the robot is disabled
 * and the Driver Station shows it as missing (see Devices and SystemStatus).
 *
 * To rename a device, change it here and in the robot configuration. The BIOBUZZ simulator
 * uses these names too, so tell whoever looks after the sim.
 *
 * The tuning OpModes (FlyMeToTheWheel, FlywheelTuner, the Pedro tuners) let you type a name in
 * Panels instead, so they may not use these.
 */
public final class HardwareNames {
    private HardwareNames() {}   // Only constants here: nothing to create.

    // Drivetrain (Kiwi: three omni wheels at 120 degrees). Used in pedro/Constants.java.
    /** Wheel A, at the back, rolling left and right. */
    public static final String DRIVE_MOTOR_A = "MotorA";
    /** Wheel B, front left. */
    public static final String DRIVE_MOTOR_B = "MotorB";
    /** Wheel C, front right. */
    public static final String DRIVE_MOTOR_C = "MotorC";
    /** The goBILDA Pinpoint odometry computer. */
    public static final String PINPOINT = "pinpoint";

    // Launchers
    public static final String POLLEN_FLYWHEEL = "PollenFlywheel";
    public static final String NECTAR_FLYWHEEL = "NectarFlywheel";
    public static final String POLLEN_GATE = "pollenGate";
    public static final String NECTAR_GATE = "nectarGate";

    // Intake
    /** The motor that drives both intake wheels. */
    public static final String INTAKE_MOTOR = "IntakeMotor";
    /** The servos that swing the intake arms between stowed and deployed. */
    public static final String INTAKE_SERVO_LEFT = "IntakeServoLeft";
    public static final String INTAKE_SERVO_RIGHT = "IntakeServoRight";

    // Vision
    /** The Limelight 3A. */
    public static final String LIMELIGHT = "limelight";
    /** The servo that tilts the Limelight between looking at the HIVE and looking at the floor. */
    public static final String CAMERA_TILT = "cameraTilt";

    // Lights
    /** The REV Blinkin LED driver, plugged into a servo port. */
    public static final String BLINKIN = "blinkin";
}
