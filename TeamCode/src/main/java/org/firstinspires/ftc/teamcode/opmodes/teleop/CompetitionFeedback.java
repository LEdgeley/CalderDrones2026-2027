package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.commands.LaunchCommands;
import org.firstinspires.ftc.teamcode.helpers.Debounce;
import org.firstinspires.ftc.teamcode.helpers.LightBar;
import org.firstinspires.ftc.teamcode.launch.MovingShot;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

/**
 * What Competition TeleOp tells its drivers: the gamepads' rumbles and light bars, and the telemetry.
 * It only reads the OpMode, and never changes what the robot does.
 *
 * Light bars: the gunner's shows the aim (blue-green turning, green locked) and launches (orange
 * waiting), the driver's the collect (purple), a reject (red-orange) and the intake (green-blue).
 * With nothing going on they're the alliance's colour, dimmed. On one gamepad (Practice TeleOp) it shows the
 * gunner's when there is any, else the driver's.
 */
@Configurable
public class CompetitionFeedback {
    // Rumbles (ms)
    public static int queuedRumbleMs = 120;
    public static int lockedRumbleMs = 300;
    public static int cancelledRumbleMs = 700;
    public static int collectOverRumbleMs = 300;
    /** While moving, the aim can lose its lock for a moment. It only rumbles again after losing it for this long (s). */
    public static double relockSeconds = 1.0;

    private final CompetitionTeleOp teleOp;
    private final Gamepad gunner;
    private final LightBar driverLight, gunnerLight;  // the same one with one gamepad
    private final TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    private String lastFeedback = "";
    private final Debounce aimLock = new Debounce();

    CompetitionFeedback(CompetitionTeleOp teleOp) {
        this.teleOp = teleOp;
        driverLight = new LightBar(teleOp.gamepad1);
        gunner = teleOp.gunnerGamepad();
        gunnerLight = gunner == teleOp.gamepad1 ? driverLight : new LightBar(gunner);
    }

    // Rumbles

    void launchQueued() {
        rumble(gunner, queuedRumbleMs, "Gunner: launch queued");
    }

    void launcherRetried() {
        rumble(gunner, queuedRumbleMs, "Gunner: launcher fault retried");
    }

    void gunnerCancelled() {
        rumble(gunner, cancelledRumbleMs, "Gunner: cancelled");
    }

    void launchDropped(String why) {
        rumble(gunner, cancelledRumbleMs, "Gunner: launch cancelled, " + why);
    }

    void collectOver() {
        rumble(teleOp.gamepad1, collectOverRumbleMs, "Driver: collect over");
    }

    void headingReZeroed() {
        rumble(teleOp.gamepad1, queuedRumbleMs, "Driver: field heading re-zeroed");
    }

    private void rumble(Gamepad gamepad, int ms, String what) {
        gamepad.rumble(ms);
        lastFeedback = what;
    }

    /** During INIT: both light bars show the alliance. */
    void showAlliance() {
        driverLight.show(allianceColour());
        gunnerLight.show(allianceColour());
    }

    /** Call at the end of every loop. */
    void update() {
        if (!isAiming()) aimLock.reset();  // a new aim's first lock always rumbles
        if (aimLock.becameTrue(isLocked(), relockSeconds, System.nanoTime())) {
            rumble(gunner, lockedRumbleMs, "Gunner: aim locked");
        }
        double[] gunnerColour = gunnerColour(), driverColour = driverColour();
        double[] idle = dim(allianceColour());
        if (gunnerLight == driverLight) {
            driverLight.show(gunnerColour != null ? gunnerColour : driverColour != null ? driverColour : idle);
        } else {
            gunnerLight.show(gunnerColour != null ? gunnerColour : idle);
            driverLight.show(driverColour != null ? driverColour : idle);
        }
        // Telemetry is only built when Panels is due to send it, to keep the loop fast
        if (telemetryM.getShouldUpdateLines()) showTelemetry();
    }

    /** Null when the gunner has nothing going on. */
    private double[] gunnerColour() {
        if (isLocked()) return new double[]{0, 1, 0};
        if (isAiming()) return new double[]{0, 0.4, 1};
        if (teleOp.pollenLaunch.isWaiting() || teleOp.nectarLaunch.isWaiting() || teleOp.fireAll.isScheduled()) {
            return new double[]{1, 0.6, 0};
        }
        return null;
    }

    /** Null when the driver has nothing going on. */
    private double[] driverColour() {
        if (isRunning(teleOp.collectCommand)) return new double[]{0.6, 0, 1};
        if (teleOp.rejectBall.isScheduled()) return new double[]{1, 0.3, 0};
        if (teleOp.intakeIn.isScheduled()) return new double[]{0, 1, 0.6};
        return null;
    }

    private static double[] allianceColour() {
        return CompetitionTeleOp.alliance == Alliance.RED ? new double[]{1, 0, 0} : new double[]{0, 0, 1};
    }

    private static double[] dim(double[] colour) {
        return new double[]{colour[0] * 0.3, colour[1] * 0.3, colour[2] * 0.3};
    }

    // The aim and collect are null when the drive is disabled

    private static boolean isRunning(Command command) {
        return command != null && command.isScheduled();
    }

    private boolean isAiming() {
        return isRunning(teleOp.aim);
    }

    private boolean isLocked() {
        return teleOp.aim != null && teleOp.aim.isLocked();
    }

    private void showTelemetry() {
        Shooter shooter = teleOp.shooter;
        MovingShot movingShot = teleOp.movingShot;
        HiveTarget target = shooter.target();

        teleOp.status.addTelemetry(telemetryM);
        shooter.addFaults(telemetryM, gunnerLight == driverLight ? " (triangle retries)" : " (gunner triangle retries)");
        telemetryM.addData("Alliance", CompetitionTeleOp.alliance);
        telemetryM.addData("Driver", isRunning(teleOp.collectCommand) ? "COLLECTING"
                : teleOp.rejectBall.isScheduled() ? "REJECTING" : teleOp.intakeIn.isScheduled() ? "INTAKE IN" : "DRIVING");
        telemetryM.addData("Gunner", isLocked() ? "AIM LOCKED" : isAiming() ? "AIMING" : "IDLE");
        if (isAiming()) {
            double error = Math.toDegrees(Angle.normalizeSigned(movingShot.heading() - teleOp.follower.pose().heading()));
            telemetryM.addData("Aim", String.format("%s, %.1f deg off, %.2f rad/s",
                    shooter.aim.isFromVision() ? "camera" : "odometry", error, teleOp.follower.twist().omega));
            telemetryM.addData("Moving Shot", !MovingShot.enabled ? "OFF"
                    : String.format("%.2f m/s, %.0f%% chance, %s", movingShot.speed(), 100 * movingShot.chance(),
                            movingShot.isReady() ? "ok" : "waiting (slow down, stop or keep steady)"));
        }
        telemetryM.addData("Pollen Launch", launchState(teleOp.pollenLaunch));
        telemetryM.addData("Nectar Launch", launchState(teleOp.nectarLaunch));
        telemetryM.addData("Fire All", teleOp.fireAll.isScheduled() ? "FIRING (" + teleOp.fireAll.feeds() + " fed)" : "OFF");
        telemetryM.addData("Camera", shooter.camera.getMode() + (shooter.camera.isSettled() ? "" : " (moving)"));
        telemetryM.addData("Shot Distance", !teleOp.readiness.isReady() ? "waiting" : target != null ? "tags"
                : shooter.aim.shotPoint(isAiming()) != null ? "tags seen earlier" : "odometry");
        telemetryM.addData("Last Feedback", lastFeedback);
        telemetryM.addData("Shot Position", teleOp.shotQuality
                + (teleOp.cellStatus() == HiveTracker.Status.UP ? "" : " (CELL not confirmed up)"));
        telemetryM.addData("HIVE", shooter.hive.describe());
        telemetryM.addData("Tags Seen", target != null ? target.tagCount : 0);
        if (teleOp.collect != null) teleOp.collect.addTelemetry(telemetryM);
        if (teleOp.drive != null) teleOp.drive.addTelemetry(telemetryM);
        telemetryM.addData("pollen.ready", shooter.pollen.isReady());
        telemetryM.addData("nectar.ready", shooter.nectar.isReady());
        telemetryM.update(teleOp.telemetry);
    }

    private static String launchState(LaunchCommands.Launch launch) {
        if (launch.isWaitingForCell()) return "QUEUED (can't see that the CELL is up)";
        return launch.isWaiting() ? "QUEUED" + (launch.waiting() > 1 ? " (" + launch.waiting() + " balls)" : "") : launch.isScheduled() ? "FIRING" : "IDLE";
    }
}
