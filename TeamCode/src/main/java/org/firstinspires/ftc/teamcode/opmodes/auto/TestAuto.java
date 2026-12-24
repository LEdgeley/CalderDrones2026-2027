package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * Drives path 1 (for driveTimeoutMs at most, in case something is in the way), then aims at our HIVE
 * (HiveAim, as the TeleOp's auto-aim does) while holding the end of the path, and fires pollenShots
 * Pollen. Each shot waits until the Pollen flywheel is at speed and the heading has settled on the aim.
 *
 * The Pollen flywheel runs from the start: at the RPM for odometry's distance to the CELL until
 * the camera sees our tags, then for the camera's.
 */
@Autonomous(name = "Test Auto", group = "Autonomous")
@Configurable
public class TestAuto extends LinearOpMode {

    /** Which HIVE to aim at. */
    public static Alliance alliance = Alliance.RED;
    public static int pollenShots = 4;
    /** Path 1 is about 50 inches. If the robot hasn't finished it by now it's blocked, so it shoots from where it is. */
    public static double driveTimeoutMs = 5000;
    /** After each feed, wait this long before the next shot can fire, so the ball clears and the gate closes. */
    public static double shotIntervalMs = 500;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    private Follower follower;
    private BulkCache bulkCache;
    private Shooter shooter;

    /** Whether the robot is holding the end of path 1 and aiming at the HIVE. */
    private boolean aiming = false;
    private int shotsFired = 0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(8.3, 23, 180);
    private final Pose path1 = poseFactory.of(57.1444, 10.3322, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                race(lazy(() -> follow(follower, path1())), waitMs(driveTimeoutMs)),
                instant(this::startAiming),
                repeat(sequential(
                        waitUntil(this::readyToFire),
                        instant(this::firePollen),
                        waitMs(shotIntervalMs)
                ), pollenShots)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        bulkCache = new BulkCache(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new Shooter(hardwareMap, alliance);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {  // cancelled in INIT: nothing ran, so there's nothing to hand to TeleOp
            shooter.camera.stop();
            return;
        }
        bulkCache.clear();
        shooter.start();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            bulkCache.clear();

            follower.update();
            shooter.update(alliance, follower.pose());
            holdAim();
            shooter.pollen.flywheel.runToRPM(shooter.rpmFor(shooter.pollen, aiming));  // it has no Nectar to shoot
            Scheduler.execute();
            if (drawOnField) FieldDrawing.draw(follower);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            if (aiming) {
                telemetry.addData("Aim", shooter.aim.isFromVision() ? "Vision" : "Odometry");
                telemetry.addData("Aim error (deg)", Math.toDegrees(shooter.headingError()));
                telemetry.addData("Shots fired", "%d of %d", shotsFired, pollenShots);
            }
            telemetry.addData("Pollen RPM", "%.0f / %.0f", shooter.pollen.flywheel.filteredRPM(), shooter.pollen.flywheel.targetRPM());
            telemetry.addData("Pollen ready", shooter.pollen.isReady());

            telemetry.update();
        }

        MatchState.save(alliance, follower.pose());
        shooter.camera.stop();
    }

    /**
     * Path 1 from where the robot actually is when it starts (not exactly where it was placed) to the
     * planned end of path 1. Built when the step starts, not when the routine is.
     */
    public Path path1() {
        Pose from = follower.pose();
        return Paths.line(from, path1).linear(from, path1);
    }

    private void startAiming() {
        shooter.startAiming();
        aiming = true;
        holdAim();
    }

    /** While aiming, hold the end of path 1 turned to the HIVE. */
    private void holdAim() {
        if (aiming) follower.hold(new Pose(path1.x(), path1.y(), shooter.heading()));
    }

    private boolean readyToFire() {
        return shooter.pollen.isReady() && shooter.isLocked(follower.twist().omega);
    }

    private void firePollen() {
        shooter.pollen.fire();
        shotsFired++;
    }
}
