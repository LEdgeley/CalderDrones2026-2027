package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.helpers.Devices;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.vision.LimelightConstants.*;

/**
 * The Limelight on its tilt mount. In TAGS mode (the default) it looks up at the HIVE and finds the
 * target CELL; in FLOOR mode it looks down and finds balls on the floor (findBalls()). setMode()
 * swings the mount and switches pipeline; results are ignored for tiltSettleMs while it does.
 *
 * Finding the centre of our HIVE's target CELL using the AprilTags under its CELLs:
 *
 * Only our alliance's HIVE tags are used. If tags from both of its CELLs are in view, the largest
 * tag decides which CELL is the target, and every visible tag of that CELL is averaged.
 *
 * Per tag:
 * 1. The tag's position in camera space is moved into the robot frame using the camera mount
 *    constants, giving where the tag is.
 * 2. The camera's position in the tag's own frame shows which side of the tag the camera is on, and
 *    from that, which way the tag faces in the robot frame. The tag's angles are not used, because
 *    the SDK labels Limelight's camera-space angles inconsistently. The tags' downward tilt comes
 *    from tagFacingDownDegrees.
 * 3. tagToTargetOffset then moves from the tag to the centre of the CELL's open face.
 *
 * Which way the HIVE is tilted (findHiveTilt()) comes from the same tags, but separately: HiveTiltSolver
 * fits all their corners at once. HiveTracker turns that into which CELL is up.
 *
 * Finding balls: the floor pipeline (TeamCode/limelight/floor_balls.py) reports each ball's kind
 * and its centre and radius in pixels. The ray through the centre is followed down to the height of
 * a ball's centre above the floor, which gives the ball's position on the floor in the robot frame.
 *
 * If the Limelight isn't in the configuration (or won't start), vision is disabled and findTarget()
 * always returns null, as if no tags were in view. Without the tilt servo the camera stays at the
 * shooting pitch and FLOOR mode is unavailable.
 */
public class LimelightCamera {
    public enum Mode { TAGS, FLOOR }

    private final Limelight3A limelight;  // null when vision is disabled
    private final Servo tilt;  // null when the tilt servo is missing: no FLOOR mode
    private boolean tiltSet;  // false until START in a TeleOp: nothing has moved the mount yet
    private Alliance alliance;
    private Mode mode = Mode.TAGS;
    private final ElapsedTime modeTimer = new ElapsedTime();
    /** The latest image's number, the Limelight's timestamp and pipeline for it, and when it was captured. */
    private long frame = 0;
    private double frameTimestamp;
    private int framePipeline;
    private long frameCaptureNanos;
    /** The last image findHiveTilt() worked on, and what it found. */
    private long tiltFrame = -1;
    private HiveReading tiltReading;

    /** For an auto: swings the mount to the shooting pitch now, in INIT. */
    public LimelightCamera(HardwareMap hardwareMap, Alliance alliance) {
        this(hardwareMap, alliance, true);
    }

    /** For a TeleOp: the mount doesn't move until start(), as nothing may between AUTO and TELEOP (rule G403). */
    public static LimelightCamera forTeleOp(HardwareMap hardwareMap, Alliance alliance) {
        return new LimelightCamera(hardwareMap, alliance, false);
    }

    private LimelightCamera(HardwareMap hardwareMap, Alliance alliance, boolean swingNow) {
        this.alliance = alliance;
        tiltSet = swingNow;
        limelight = Devices.get(hardwareMap, Limelight3A.class, deviceName, l -> {
            l.setPollRateHz(pollRateHz);
            l.pipelineSwitch(aprilTagPipeline);
            l.start();
        });
        tilt = Devices.get(hardwareMap, Servo.class, tiltServoName, s -> { if (swingNow) s.setPosition(shootingServoPosition); });
    }

    /** Call at START: swings a TeleOp's mount to the shooting pitch, from wherever the auto left it. */
    public void start() {
        if (tiltSet) return;
        tiltSet = true;
        if (tilt == null) return;
        tilt.setPosition(shootingServoPosition);
        modeTimer.reset();
    }

    /** Names of what's missing for FLOOR mode (the Limelight or its tilt servo), or "" if nothing. */
    public String floorMissingDevices() {
        return Devices.join(Devices.missing(limelight, deviceName), Devices.missing(tilt, tiltServoName));
    }

    public boolean isFloorAvailable() {
        return limelight != null && tilt != null;
    }

    /** Swing the mount and switch pipeline. FLOOR is ignored if the tilt servo or Limelight is missing. */
    public void setMode(Mode newMode) {
        if (newMode == mode || (newMode == Mode.FLOOR && !isFloorAvailable())) return;
        mode = newMode;
        if (tilt != null) tilt.setPosition(mode == Mode.FLOOR ? intakeServoPosition : shootingServoPosition);
        if (limelight != null) limelight.pipelineSwitch(mode == Mode.FLOOR ? floorPipeline : aprilTagPipeline);
        modeTimer.reset();
    }

    public Mode getMode() {
        return mode;
    }

    /** Whether the mount has finished swinging since the last setMode() (or start(), in a TeleOp). */
    public boolean isSettled() {
        return tiltSet && modeTimer.milliseconds() >= tiltSettleMs;
    }

    /** Whether the Limelight was found and started. */
    public boolean isAvailable() {
        return limelight != null;
    }

    /** The Limelight's name in quotes if it's missing, otherwise "". */
    public String missingDevices() {
        return Devices.missing(limelight, deviceName);
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    /**
     * The current target, or null if none of our HIVE's tags are in view or the latest result is
     * too old (or vision is disabled, or the camera isn't settled in TAGS mode). The same image is
     * returned on each loop until a new one arrives; its frame number says which it is, and its
     * captureNanos when it was taken (pair it with the robot's pose then, from a PoseHistory).
     */
    public HiveTarget findTarget() {
        LLResult result = latestResult(Mode.TAGS, aprilTagPipeline);
        if (result == null || !result.isValid()) return null;

        // The largest of our alliance's tags decides which CELL is the target
        LLResultTypes.FiducialResult largest = null;
        HiveTarget.Cell cell = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            HiveTarget.Cell tagCell = cellOf(tag.getFiducialId());
            if (tagCell == null || !isRaised(tag)) continue;
            if (largest == null || tag.getTargetArea() > largest.getTargetArea()) {
                largest = tag;
                cell = tagCell;
            }
        }
        if (largest == null) return null;

        // Average the target estimate from every visible tag of that CELL, weighted by tag area
        double sumX = 0, sumY = 0, sumZ = 0, sumWeight = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (cellOf(tag.getFiducialId()) != cell || !isRaised(tag)) continue;
            double[] estimate = targetFromTag(tag, tag.getFiducialId() - firstTag(cell));
            if (estimate == null) continue;
            double weight = tag.getTargetArea();
            sumX += estimate[0] * weight;
            sumY += estimate[1] * weight;
            sumZ += estimate[2] * weight;
            sumWeight += weight;
            count++;
        }
        if (count == 0 || sumWeight <= 0) return null;

        return new HiveTarget(cell, sumX / sumWeight, sumY / sumWeight, sumZ / sumWeight,
                count, largest.getFiducialId(), result.getStaleness(), frame, frameCaptureNanos);
    }

    /**
     * Which way our HIVE is tilted, from all of its tags in view (both CELLs'), or null if there are
     * none or the latest result is no use (as findTarget()). It's only worked out once for each image.
     *
     * It uses the tags' corners. If the Limelight doesn't send them, it falls back on each tag's own 3D
     * pose, which is less certain.
     */
    public HiveReading findHiveTilt() {
        LLResult result = latestResult(Mode.TAGS, aprilTagPipeline);
        if (result == null || !result.isValid()) return null;
        if (frame == tiltFrame) return tiltReading;
        tiltFrame = frame;
        tiltReading = null;

        HiveTiltSolver solver = new HiveTiltSolver(cameraUp, shootingPitch, cameraRoll,
                imageWidth, imageHeight, horizontalFovDegrees, verticalFovDegrees);
        List<HiveTiltSolver.SeenTag> tags = new ArrayList<>();
        List<Double> singleTilts = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            HiveTarget.Cell cell = cellOf(tag.getFiducialId());
            if (cell == null) continue;
            double[][] corners = corners(tag);
            if (corners != null) {
                tags.add(new HiveTiltSolver.SeenTag(cell, tag.getFiducialId() - firstTag(cell), corners));
            }
            Position cameraInTag = metres(tag.getCameraPoseTargetSpace());
            if (cameraInTag != null && cameraInTag.z > 0) {
                double tilt = solver.tiltFromTag(cell, cameraInTag.y, cameraInTag.z);
                if (!Double.isNaN(tilt)) singleTilts.add(tilt);
            }
        }
        if (!tags.isEmpty()) {
            HiveTiltSolver.Result tilt = solver.solve(tags);
            if (tilt != null) tiltReading = new HiveReading(tilt.tiltDegrees, tilt.sdDegrees, frame, frameCaptureNanos);
        } else if (!singleTilts.isEmpty()) {
            Collections.sort(singleTilts);
            tiltReading = new HiveReading(singleTilts.get(singleTilts.size() / 2),
                    singleTagSdDegrees / Math.sqrt(singleTilts.size()), frame, frameCaptureNanos);
        }
        return tiltReading;
    }

    /** The tag's four corners in pixels, or null if the Limelight didn't send them. */
    private static double[][] corners(LLResultTypes.FiducialResult tag) {
        List<List<Double>> points = tag.getTargetCorners();
        if (points == null || points.size() != 4) return null;
        double[][] corners = new double[4][];
        for (int i = 0; i < 4; i++) {
            List<Double> point = points.get(i);
            if (point.size() < 2) return null;
            corners[i] = new double[] {point.get(0), point.get(1)};
        }
        return corners;
    }

    /**
     * The balls in view, nearest first (at most floor_balls.py's MAX_BALLS), or null if there's no
     * usable floor result: not settled in FLOOR mode, the result is too old, or vision is disabled.
     * An empty list means the camera is looking and sees no balls.
     */
    public List<FloorBall> findBalls() {
        LLResult result = latestResult(Mode.FLOOR, floorPipeline);
        if (result == null) return null;
        double[] out = result.getPythonOutput();
        List<FloorBall> balls = new ArrayList<>();
        if (out == null || out.length < 1) return balls;

        double fx = imageWidth / 2.0 / Math.tan(Math.toRadians(horizontalFovDegrees) / 2);
        double fy = imageHeight / 2.0 / Math.tan(Math.toRadians(verticalFovDegrees) / 2);
        int count = (int) out[0];
        for (int i = 0; i < count && 1 + 4 * i + 3 < out.length; i++) {
            FloorBall.Kind kind = FloorBall.Kind.fromCode((int) out[1 + 4 * i]);
            if (kind == null) continue;
            double px = out[2 + 4 * i], py = out[3 + 4 * i];
            // Direction of the ray through the ball's centre, in camera space, then in the robot frame
            double[] d = rotateToRobot((px - imageWidth / 2.0) / fx, (py - imageHeight / 2.0) / fy, 1.0, intakePitch);
            double radius = kind.diameter / 2;
            if (d[2] >= -1e-6) continue;  // at or above the horizon: not on the floor
            double t = (radius - cameraUp) / d[2];
            balls.add(new FloorBall(kind, cameraForward + t * d[0], cameraLeft + t * d[1],
                    frame, frameCaptureNanos));
        }
        return balls;
    }

    /** The latest result if the camera is settled in this mode and it's from this pipeline and fresh, else null. */
    private LLResult latestResult(Mode wanted, int pipeline) {
        if (limelight == null || mode != wanted || !isSettled()) return null;
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getStaleness() > maxStalenessMs || result.getPipelineIndex() != pipeline) {
            return null;
        }
        noteFrame(result);
        return result;
    }

    /**
     * Number a result that's a new image, and work out when it was captured: before it reached the
     * hub (its staleness) by the Limelight's capture and processing time. The same image polled again
     * keeps its number and capture time.
     */
    private void noteFrame(LLResult result) {
        if (frame > 0 && result.getTimestamp() == frameTimestamp && result.getPipelineIndex() == framePipeline) return;
        frame++;
        frameTimestamp = result.getTimestamp();
        framePipeline = result.getPipelineIndex();
        double latencyMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        frameCaptureNanos = System.nanoTime() - (long) (latencyMs * 1e6);
    }

    /** Estimate of the open face's centre in the robot frame from one tag, or null if it has no 3D pose. */
    private double[] targetFromTag(LLResultTypes.FiducialResult tag, int index) {
        Position tagInCamera = metres(tag.getTargetPoseCameraSpace());
        Position cameraInTag = metres(tag.getCameraPoseTargetSpace());
        if (tagInCamera == null || cameraInTag == null || tagInCamera.z <= 0) return null;

        // 1. Tag position in the robot frame
        double[] tagInRobot = cameraToRobot(tagInCamera.x, tagInCamera.y, tagInCamera.z);

        // 2. Which way the tag faces. Target space: +X right as seen facing the tag (horizontal),
        // +Y down the tag's face, +Z out of the tag. With the tag tilted to face down by tilt, the
        // horizontal distance of the camera in front of the tag is z*cos(tilt) - y*sin(tilt).
        double tilt = Math.toRadians(tagFacingDownDegrees);
        double inFront = cameraInTag.z * Math.cos(tilt) - cameraInTag.y * Math.sin(tilt);
        // The camera is at angle beta from the tag's horizontal facing direction, towards the tag's right
        double beta = Math.atan2(cameraInTag.x, inFront);
        double toCameraX = cameraForward - tagInRobot[0];
        double toCameraY = cameraLeft - tagInRobot[1];
        double length = Math.hypot(toCameraX, toCameraY);
        if (length < 1e-6) return null;
        toCameraX /= length;
        toCameraY /= length;
        // The tag's "out" direction is the tag-to-camera direction turned back by beta (clockwise)
        double outX = toCameraX * Math.cos(beta) + toCameraY * Math.sin(beta);
        double outY = -toCameraX * Math.sin(beta) + toCameraY * Math.cos(beta);
        // The tag's "right" as seen facing it is its "out" direction turned 90 degrees anticlockwise
        double rightX = -outY;
        double rightY = outX;

        // 3. Move from the tag to the centre of the open face
        double[] offset = tagToTargetOffset[index];
        return new double[] {
                tagInRobot[0] + offset[0] * rightX + offset[1] * outX,
                tagInRobot[1] + offset[0] * rightY + offset[1] * outY,
                tagInRobot[2] + offset[2]
        };
    }

    /** Is this tag under the raised CELL (upright as seen from the field)? */
    private boolean isRaised(LLResultTypes.FiducialResult tag) {
        Position p = metres(tag.getTargetPoseCameraSpace());
        return p != null && p.z > 0 && cameraToRobot(p.x, p.y, p.z)[2] > minTagHeight;
    }

    /**
     * Converts a point from camera space (+X right, +Y down, +Z out of the lens) to the robot frame,
     * using the camera mount position and its orientation in the shooting position.
     */
    private static double[] cameraToRobot(double cx, double cy, double cz) {
        double[] r = rotateToRobot(cx, cy, cz, shootingPitch);
        return new double[] {r[0] + cameraForward, r[1] + cameraLeft, r[2] + cameraUp};
    }

    /** Turns a direction in camera space into the robot frame's axes, for the camera at this pitch. */
    private static double[] rotateToRobot(double cx, double cy, double cz, double pitchDegrees) {
        // Camera axes to robot axes for a level, forward-facing camera
        double x = cz, y = -cx, z = -cy;

        double roll = Math.toRadians(cameraRoll);
        double pitch = Math.toRadians(pitchDegrees);
        double yaw = Math.toRadians(cameraYaw);

        // Roll about the forward axis
        double y1 = y * Math.cos(roll) - z * Math.sin(roll);
        double z1 = y * Math.sin(roll) + z * Math.cos(roll);
        // Pitch: positive tilts the forward axis upwards
        double x2 = x * Math.cos(pitch) - z1 * Math.sin(pitch);
        double z2 = x * Math.sin(pitch) + z1 * Math.cos(pitch);
        // Yaw: positive turns the forward axis to the left
        double x3 = x2 * Math.cos(yaw) - y1 * Math.sin(yaw);
        double y3 = x2 * Math.sin(yaw) + y1 * Math.cos(yaw);

        return new double[] {x3, y3, z2};
    }

    private static Position metres(Pose3D pose) {
        if (pose == null || pose.getPosition() == null) return null;
        return pose.getPosition().toUnit(DistanceUnit.METER);
    }

    /** Which of our HIVE's CELLs a tag is under, or null if it isn't one of ours. */
    private HiveTarget.Cell cellOf(int id) {
        int scoring = firstTag(HiveTarget.Cell.SCORING);
        int audience = firstTag(HiveTarget.Cell.AUDIENCE);
        if (id >= scoring && id < scoring + TAGS_PER_CELL) return HiveTarget.Cell.SCORING;
        if (id >= audience && id < audience + TAGS_PER_CELL) return HiveTarget.Cell.AUDIENCE;
        return null;
    }

    /** ID of the first of the four tags under one of our CELLs. */
    private int firstTag(HiveTarget.Cell cell) {
        if (alliance == Alliance.RED) {
            return cell == HiveTarget.Cell.SCORING ? RED_SCORING_FIRST_TAG : RED_AUDIENCE_FIRST_TAG;
        }
        return cell == HiveTarget.Cell.SCORING ? BLUE_SCORING_FIRST_TAG : BLUE_AUDIENCE_FIRST_TAG;
    }
}
