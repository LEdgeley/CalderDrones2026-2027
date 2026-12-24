package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Drives a fixed set of manoeuvres on its own and logs the odometry, to compare with a video from
 * above and find where the odometry drifts. The filming guide and the script that does the
 * comparison are in the sim's repository (BioBuzzSim, Tools/odometry).
 *
 * THE ROBOT DRIVES ITSELF, AT FULL POWER IN PLACES. It needs clear floor for travelInches / 2 +
 * leewayInches each way from where it starts, plus the robot itself. Circle, or STOP, ends the run,
 * and it stops by itself if its odometry says it has gone further than that.
 *
 * Each manoeuvre tries one thing, and the robot rests for restSeconds after it, so that its place
 * can be read from the video while it's still:
 *  still                     sitting still: the gyro's drift with time
 *  gentle, hard              the same straight lines, slowly with soft starts and stops, then at full
 *                            power with sudden ones, forward, back, left and right
 *  reversals                 full power one way then the other, without stopping between
 *  corners                   round a square at full power without turning, each corner sudden
 *  spin_slow, spin_fast      on the spot, both ways
 *  spin_reversals            half turns back and forth at full power
 *  mixed                     driving and turning at once, as in an auto
 *  goto                      driving gently back to where the next one starts
 *
 * The log is a CSV in FIRST/data/OdometryCharacterization/ on the robot, with a line each loop:
 *  time_ms                   when the Pinpoint was read, in ms since START
 *  manoeuvre, state          the name above; state is move, rest or still
 *  x, y, heading             the Pinpoint's pose, inches and radians, from (0, 0, 0) at START
 *  vx, vy, omega             its velocity, in/s and rad/s, in the same frame
 *  forward, strafe, turn     the drive powers asked for
 *  battery_v                 battery voltage (read while resting)
 */
@TeleOp(name = "Odometry Characterization", group = "Tuning")
@Configurable
public class OdometryCharacterization extends OpMode {
    /** Length of the straight lines. */
    public static double travelInches = 48;
    /** How far past the ends of them the robot may go before the run is stopped. */
    public static double leewayInches = 20;
    /** How many times the set of moving manoeuvres is done. */
    public static int repeats = 2;
    /** How long to sit still at the start, and again at the end. */
    public static double stillSeconds = 45;
    public static double restSeconds = 1.2;
    public static double gentlePower = 0.35;
    public static double hardPower = 1.0;
    public static double slowSpinPower = 0.25;
    public static double fastSpinPower = 0.8;

    // Holding a heading in the straight lines, and driving to a point: power per radian, per rad/s and per inch
    private static final double HEADING_GAIN = 1.5;
    private static final double HEADING_DAMPING = 0.15;
    private static final double POSITION_GAIN = 0.05;
    /** The least power that keeps the robot moving. */
    private static final double MIN_POWER = 0.18;
    /** Gentle moves take this long to get up to power, and this far to slow down. */
    private static final double RAMP_SECONDS = 0.7;
    private static final double RAMP_INCHES = 14;
    /**
     * Stopping distance under braking is about v * LINEAR + v^2 * QUADRATIC inches (Constants'
     * linearBrakeCoefficients and quadraticBrakeCoefficients, from the Foresight tuner). Power is
     * cut that far before the end of a hard line, so it stops about where a gentle one does.
     */
    private static final double BRAKE_LINEAR = 0.097;
    private static final double BRAKE_QUADRATIC = 0.0032;
    private static final File LOG_FOLDER = new File(AppUtil.ROBOT_DATA_DIR, "OdometryCharacterization");

    /** One manoeuvre: powers() each loop until it returns null, or timeout seconds are up. */
    private abstract class Step {
        final String name;
        final double timeout;

        Step(String name, double timeout) {
            this.name = name;
            this.timeout = timeout;
        }

        String state() {
            return "move";
        }

        void begin() {
        }

        /** The drive powers in the robot's frame, seconds after the step began, or null when it's done. */
        abstract DrivePowers powers(double seconds);
    }

    private final SystemStatus status = new SystemStatus();
    private final List<Step> steps = new ArrayList<>();
    private BulkCache bulkCache;
    private Follower follower;  // null when a drive device is missing
    private VoltageSensor voltageSensor;

    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private int current = -1;
    private boolean finished = false;
    private String ending = "";
    private double voltage = Double.NaN;

    // This loop's reading. turned is the heading without the wrap at half a turn.
    private Pose pose = Pose.zero();
    private Velocity velocity = Velocity.zero();
    private double turned = 0;

    private PrintWriter log;  // null if the file couldn't be opened
    private String logName = "";
    private String logError = "";

    @Override
    public void init() {
        bulkCache = new BulkCache(hardwareMap);
        voltageSensor = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        // Making the follower calibrates the Pinpoint's IMU: the robot has to be still
        follower = TeleOpDrive.createFollower(hardwareMap, Pose.zero(), status);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("THE ROBOT DRIVES ITSELF, at full power in places.");
        telemetry.addData("Clear floor needed", "%.0f in each way from the robot's middle, plus the robot",
                travelInches / 2 + leewayInches);
        telemetry.addLine("Start the video, then press START. Circle or STOP ends it.");
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        if (follower == null) {
            finish("no drive");
            return;
        }
        plan();
        openLog();
        follower.setPose(Pose.zero());
        runTimer.reset();
        next();
    }

    @Override
    public void loop() {
        bulkCache.clear();
        if (!finished) {
            follower.update();
            double nowMs = runTimer.milliseconds();
            Pose last = pose;
            pose = follower.pose();
            velocity = follower.velocity();
            turned += wrap(pose.heading() - last.heading());

            Step step = steps.get(current);
            double limit = travelInches / 2 + leewayInches;
            if (gamepad1.circleWasPressed()) {
                finish("stopped with circle");
            } else if (Math.abs(pose.x()) > limit || Math.abs(pose.y()) > limit) {
                finish("STOPPED: too far from the start");
            } else {
                double seconds = stepTimer.seconds();
                DrivePowers powers = seconds > step.timeout ? null : step.powers(seconds);
                record(nowMs, step, powers == null ? DrivePowers.zero() : powers);
                follower.manual(powers == null ? DrivePowers.zero() : powers);
                if (powers == null) next();
            }
        }
        if (telemetryTimer.seconds() > 0.25) {
            telemetryTimer.reset();
            showTelemetry();
        }
    }

    @Override
    public void stop() {
        if (!finished) finish("stopped");
    }

    private void next() {
        current++;
        if (current >= steps.size()) {
            finish("complete");
            return;
        }
        if (log != null) log.flush();
        if (voltageSensor != null) voltage = voltageSensor.getVoltage();
        stepTimer.reset();
        steps.get(current).begin();
    }

    private void finish(String how) {
        finished = true;
        ending = how;
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
        if (log != null) {
            log.printf(Locale.US, "# Ended: %s%n", how);
            log.close();
        }
    }

    // ---------------- The manoeuvres ----------------

    private void plan() {
        double end = travelInches / 2;
        steps.clear();
        steps.add(new Still("still", "still", stillSeconds));
        for (int i = 0; i < repeats; i++) {
            for (boolean hard : new boolean[]{false, true}) {
                String name = hard ? "hard" : "gentle";
                goTo(-end, 0);
                add(new Line(name + "_forward", end, 0, hard));
                add(new Line(name + "_back", -end, 0, hard));
                goTo(0, -end);
                add(new Line(name + "_left", 0, end, hard));
                add(new Line(name + "_right", 0, -end, hard));
            }
            goTo(-end / 2, 0);
            add(new Legs("reversals_forward", new double[][]{{end, 0}, {-end, 0}, {end, 0}, {-end, 0}, {end, 0}, {-end, 0}}));
            goTo(0, -end / 2);
            add(new Legs("reversals_left", new double[][]{{0, end}, {0, -end}, {0, end}, {0, -end}, {0, end}, {0, -end}}));
            goTo(-end / 2, -end / 2);
            add(new Legs("corners", new double[][]{{end, 0}, {0, end}, {-end, 0}, {0, -end}, {end, 0}, {0, end}, {-end, 0}, {0, -end}}));
            goTo(0, 0);
            add(new Spin("spin_slow", slowSpinPower, 2));
            add(new Spin("spin_slow", slowSpinPower, -2));
            add(new Spin("spin_fast", fastSpinPower, 3));
            add(new Spin("spin_fast", fastSpinPower, -3));
            goTo(0, 0);
            add(new Spin("spin_reversals", hardPower, 0.5, -0.5, 0.5, -0.5, 0.5, -0.5));
            goTo(0, 0);
            add(new Mixed(1));
            goTo(0, 0);
            add(new Mixed(-1));
        }
        goTo(0, 0);
        steps.add(new Still("still", "still", stillSeconds));
    }

    private void add(Step step) {
        steps.add(step);
        steps.add(new Still(step.name, "rest", restSeconds));
    }

    private void goTo(double x, double y) {
        add(new GoTo(x, y));
    }

    /** Sitting still, with the brakes on. */
    private class Still extends Step {
        final String state;
        final double seconds;

        Still(String name, String state, double seconds) {
            super(name, seconds + 1);
            this.state = state;
            this.seconds = seconds;
        }

        @Override
        String state() {
            return state;
        }

        @Override
        DrivePowers powers(double now) {
            return now < seconds ? DrivePowers.zero() : null;
        }
    }

    /** Gently to a point, facing the way the robot started. */
    private class GoTo extends Step {
        final double x, y;

        GoTo(double x, double y) {
            super("goto", 6);
            this.x = x;
            this.y = y;
        }

        @Override
        DrivePowers powers(double now) {
            double dx = x - pose.x(), dy = y - pose.y(), distance = Math.hypot(dx, dy);
            if (distance < 1.5 && Math.abs(wrap(pose.heading())) < Math.toRadians(4)
                    && Math.abs(velocity.omega) < 0.3) return null;
            double power = distance < 1 ? 0 : Range.clip(distance * POSITION_GAIN, MIN_POWER, gentlePower);
            power *= Math.min(1, 0.3 + now / RAMP_SECONDS);
            return field(power * dx / Math.max(distance, 1e-6), power * dy / Math.max(distance, 1e-6), holdHeading());
        }
    }

    /** A straight line to a point: gentle, or at full power with the power cut in time to brake to a stop. */
    private class Line extends Step {
        final double x, y;
        final boolean hard;
        double ux, uy;

        Line(String name, double x, double y, boolean hard) {
            super(name, hard ? 4 : 9);
            this.x = x;
            this.y = y;
            this.hard = hard;
        }

        @Override
        void begin() {
            // Straight along the line, not at the end point, so the direction doesn't swing round at the end
            ux = Math.signum(x);
            uy = Math.signum(y);
        }

        @Override
        DrivePowers powers(double now) {
            double left = (x - pose.x()) * ux + (y - pose.y()) * uy;
            if (hard) {
                if (left <= brakingDistance(velocity.vx * ux + velocity.vy * uy)) return null;
                return field(hardPower * ux, hardPower * uy, holdHeading());
            }
            if (left <= 0.5) return null;
            double power = Math.max(MIN_POWER, gentlePower * Math.min(now / RAMP_SECONDS, left / RAMP_INCHES));
            return field(power * ux, power * uy, holdHeading());
        }
    }

    /** Straight moves at full power, each {x, y} inches on from the last, going straight from one to the next. */
    private class Legs extends Step {
        final double[][] legs;
        int leg;
        double startX, startY;

        Legs(String name, double[][] legs) {
            super(name, 2.0 * legs.length);
            this.legs = legs;
        }

        @Override
        void begin() {
            leg = 0;
            startX = pose.x();
            startY = pose.y();
        }

        @Override
        DrivePowers powers(double now) {
            double[] l = legs[leg];
            double length = Math.hypot(l[0], l[1]), ux = l[0] / length, uy = l[1] / length;
            double left = (startX + l[0] - pose.x()) * ux + (startY + l[1] - pose.y()) * uy;
            if (left <= brakingDistance(velocity.vx * ux + velocity.vy * uy)) {
                startX += l[0];
                startY += l[1];
                leg++;
                if (leg == legs.length) return null;
                ux = Math.signum(legs[leg][0]);
                uy = Math.signum(legs[leg][1]);
            }
            return field(hardPower * ux, hardPower * uy, holdHeading());
        }
    }

    /** On the spot, through each of these numbers of turns (positive is counter-clockwise), one straight after another. */
    private class Spin extends Step {
        final double power;
        final double[] turns;
        int part;
        double target;

        Spin(String name, double power, double... turns) {
            super(name, 8 * Arrays.stream(turns).map(Math::abs).sum());
            this.power = power;
            this.turns = turns;
        }

        @Override
        void begin() {
            part = 0;
            target = turned + 2 * Math.PI * turns[0];
        }

        @Override
        DrivePowers powers(double now) {
            double direction = Math.signum(turns[part]);
            if ((target - turned) * direction <= 0) {
                part++;
                if (part == turns.length) return null;
                target += 2 * Math.PI * turns[part];
                direction = Math.signum(turns[part]);
            }
            return new DrivePowers(0, 0, power * direction);
        }
    }

    /** Round a circle a quarter of travelInches in radius from here, turning the other way as it goes. */
    private class Mixed extends Step {
        static final double SECONDS_ROUND = 4;
        final int direction;
        double centreX, centreY;

        Mixed(int direction) {
            super("mixed", 2 * SECONDS_ROUND);
            this.direction = direction;
        }

        @Override
        void begin() {
            centreX = pose.x() - travelInches / 4;
            centreY = pose.y();
        }

        @Override
        DrivePowers powers(double now) {
            if (now > 2 * SECONDS_ROUND - 0.1) return null;
            double angle = direction * 2 * Math.PI * now / SECONDS_ROUND, r = travelInches / 4;
            // Chase a point going round the circle: a push the way it's going, and towards it
            double dx = centreX + r * Math.cos(angle) - pose.x(), dy = centreY + r * Math.sin(angle) - pose.y();
            double px = -direction * Math.sin(angle) * gentlePower + dx * POSITION_GAIN;
            double py = direction * Math.cos(angle) * gentlePower + dy * POSITION_GAIN;
            return field(Range.clip(px, -0.7, 0.7), Range.clip(py, -0.7, 0.7), -direction * slowSpinPower);
        }
    }

    /** Powers along the axes the robot started on, turned into its own frame. */
    private DrivePowers field(double x, double y, double turn) {
        double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
        return new DrivePowers(c * x + s * y, c * y - s * x, turn);
    }

    /** The turn power that keeps the robot facing the way it started. */
    private double holdHeading() {
        return Range.clip(-wrap(pose.heading()) * HEADING_GAIN - velocity.omega * HEADING_DAMPING, -0.4, 0.4);
    }

    private static double brakingDistance(double speed) {
        return speed <= 0 ? 0 : speed * BRAKE_LINEAR + speed * speed * BRAKE_QUADRATIC;
    }

    private static double wrap(double angle) {
        return Angle.normalizeSigned(angle);
    }

    // ---------------- Log file and telemetry ----------------

    private void openLog() {
        String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
        File file = new File(LOG_FOLDER, "odometry_" + stamp + ".csv");
        try {
            if (!LOG_FOLDER.isDirectory() && !LOG_FOLDER.mkdirs()) throw new IOException("can't create " + LOG_FOLDER);
            log = new PrintWriter(new BufferedWriter(new FileWriter(file)));
            logName = file.getName();
            log.printf(Locale.US, "# Odometry Characterization, started %s%n",
                    new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()));
            log.printf(Locale.US, "# travel %.1f in, %d repeats, still %.0f s, rest %.1f s, powers: gentle %.2f, hard %.2f, spins %.2f and %.2f%n",
                    travelInches, repeats, stillSeconds, restSeconds, gentlePower, hardPower, slowSpinPower, fastSpinPower);
            log.println("time_ms,manoeuvre,state,x,y,heading,vx,vy,omega,forward,strafe,turn,battery_v");
        } catch (IOException e) {
            log = null;
            logError = e.getMessage();
            RobotLog.ee("OdometryCharacterization", e, "Couldn't open the odometry log");
        }
    }

    private void record(double ms, Step step, DrivePowers powers) {
        if (log == null) return;
        log.printf(Locale.US, "%.1f,%s,%s,%.4f,%.4f,%.6f,%.2f,%.2f,%.4f,%.3f,%.3f,%.3f,%.2f%n", ms, step.name, step.state(),
                pose.x(), pose.y(), pose.heading(), velocity.vx, velocity.vy, velocity.omega,
                powers.forward(), powers.strafe(), powers.turn(), voltage);
    }

    private void showTelemetry() {
        status.addTelemetry(telemetry);
        if (finished) {
            telemetry.addData("Finished", ending);
        } else {
            telemetry.addData("Now", "%s (%d of %d)", steps.get(current).name, current + 1, steps.size());
            telemetry.addLine("Circle or STOP ends it");
        }
        telemetry.addData("Time", "%.0f s", runTimer.seconds());
        telemetry.addData("Pose", "%.1f, %.1f in, %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (log != null) {
            telemetry.addData("Log", "FIRST/data/OdometryCharacterization/" + logName);
        } else {
            telemetry.addData("Log", "NOT RECORDING: " + logError);
        }
        telemetry.update();
    }
}
