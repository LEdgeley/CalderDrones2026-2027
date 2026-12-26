package org.firstinspires.ftc.teamcode.launch;

import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gates;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.helpers.Units;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveCells;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;

/**
 * Everything it takes to shoot: both launchers, their gates, the camera and the aim at our HIVE. The
 * TeleOps and autos all use it, so the order things have to happen in is only written down here.
 *
 * At START call start(). Then every loop:
 *  1. follower.update()
 *  2. update(), which looks for the target, closes the gates and works out the aim
 *  3. the buttons or commands, which may call startAiming()
 *  4. setSpeeds(), as the flywheels' speeds and the aim's heading go by the same point
 * It doesn't turn the robot: hold or drive it to heading() while aiming.
 */
public class Shooter {
    public final BallLauncher pollen, nectar;
    public final LimelightCamera camera;
    /** The robot's recent poses, for pairing a camera image with where the robot was. CollectAssist uses them too. */
    public final PoseHistory poses = new PoseHistory();
    public final HiveAim aim = new HiveAim(poses);
    /** Which of our HIVE's CELLs is up. */
    public final HiveTracker hive = new HiveTracker();
    private final Gates gates;

    // This loop's
    private Alliance alliance;
    private Pose pose;
    private HiveTarget target;
    private double heading = 0.0;

    /** Working out the RPM tables takes about two seconds on the Control Hub, the first time only. */
    public Shooter(HardwareMap hardwareMap, Alliance alliance) {
        this(hardwareMap, new Gates(hardwareMap), new LimelightCamera(hardwareMap, alliance));
    }

    /** For a TeleOp: the gates and the camera don't move until start() (see Gates.forTeleOp). */
    public static Shooter forTeleOp(HardwareMap hardwareMap, Alliance alliance) {
        return new Shooter(hardwareMap, Gates.forTeleOp(hardwareMap), LimelightCamera.forTeleOp(hardwareMap, alliance));
    }

    private Shooter(HardwareMap hardwareMap, Gates gates, LimelightCamera camera) {
        this(new BallLauncher(Flywheel.pollen(hardwareMap), RpmTable.forLauncher(LaunchModel.Launcher.POLLEN), gates.pollen),
                new BallLauncher(Flywheel.nectar(hardwareMap), RpmTable.forLauncher(LaunchModel.Launcher.NECTAR), gates.nectar),
                gates, camera);
    }

    /** From parts already made, for tests. */
    public Shooter(BallLauncher pollen, BallLauncher nectar, Gates gates, LimelightCamera camera) {
        this.pollen = pollen;
        this.nectar = nectar;
        this.gates = gates;
        this.camera = camera;
    }

    /** Notes the parts with missing devices. */
    public void check(SystemStatus status) {
        status.check("Nectar launcher", nectar.flywheel.missingDevices());
        status.check("Pollen launcher", pollen.flywheel.missingDevices());
        status.check("Feed gates", gates.missingDevices());
        status.check("Vision", camera.missingDevices());
        status.check("Floor vision (collect)", camera.floorMissingDevices());
    }

    /** Call at START, after BulkCache.clear(). */
    public void start() {
        nectar.flywheel.reset();
        pollen.flywheel.reset();
        gates.start();
        camera.start();
    }

    /**
     * Call every loop, aiming or not, so the aim has the robot's recent poses when one starts.
     *
     * @param pose the robot's pose now, or null with no odometry
     */
    public void update(Alliance alliance, Pose pose) {
        if (alliance != this.alliance) hive.reset();
        this.alliance = alliance;
        this.pose = pose;
        camera.setAlliance(alliance);
        target = camera.findTarget();
        hive.update(camera.findHiveTilt());
        gates.update();
        if (pose != null) {
            poses.record(pose);
            heading = aim.update(alliance, target, pose);
        }
    }

    /** Start a new aim, forgetting any earlier target. heading() is right for it straight away. */
    public void startAiming() {
        aim.reset();
        if (pose != null) heading = aim.update(alliance, target, pose);
    }

    /** Runs both flywheels at the speed for the distance. */
    public void setSpeeds(boolean aiming) {
        nectar.flywheel.runToRPM(rpmFor(nectar, aiming));
        pollen.flywheel.runToRPM(rpmFor(pollen, aiming));
    }

    /** The speed for the distance: to the point the aim is on, the camera's target or odometry's nearest CELL. */
    public double rpmFor(BallLauncher launcher, boolean aiming) {
        return launcher.rpmTable.rpmFor(aim.shotPoint(aiming), target, alliance, pose);
    }

    /** The camera's target this loop, or null if no tags are in view. */
    public HiveTarget target() {
        return target;
    }

    /**
     * Whether the CELL a shot would go at is up: the one the camera has found, or our nearest one. With
     * neither the camera nor odometry there's no telling which that is, so it's UNSURE.
     */
    public HiveTracker.Status cellStatus() {
        if (target != null) return hive.status(target.cell);
        return pose != null ? hive.status(HiveCells.nearest(alliance, pose.x(), pose.y())) : HiveTracker.Status.UNSURE;
    }

    /** The field heading that points the robot at the target, standing still. */
    public double heading() {
        return heading;
    }

    /** How far the robot has to turn to heading(), -pi to pi. */
    public double headingError() {
        return pose == null ? 0.0 : Angle.normalizeSigned(heading - pose.heading());
    }

    /** Whether the robot, turning at turnRate (rad/s), is pointing at the target and settled. */
    public boolean isLocked(double turnRate) {
        return HiveAim.isLocked(headingError(), turnRate);
    }

    /**
     * Whether a robot moving at this velocity (inches/s) has stopped, for a shot aimed standing still. The ball
     * keeps the robot's velocity, so even coasting the last inch to a stop can carry it past the CELL.
     */
    public static boolean isStill(Velocity velocity) {
        return Units.inchesToMetres(Math.hypot(velocity.vx, velocity.vy)) < MovingShot.stillSpeed;
    }

    public boolean hasFault() {
        return pollen.hasFault() || nectar.hasFault();
    }

    /** A line for each launcher with a fault, ending with hint (what to do about it, or ""). */
    public void addFaults(TelemetryManager telemetryM, String hint) {
        if (pollen.hasFault()) telemetryM.addLine("Pollen launcher FAULT: " + pollen.flywheel.faultMessage() + hint);
        if (nectar.hasFault()) telemetryM.addLine("Nectar launcher FAULT: " + nectar.flywheel.faultMessage() + hint);
    }
}
