package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * The HIVE's tilt from the tags a camera would see. The pictures are worked out here from the tag
 * positions in the field CAD (Data/targets.json in the sim), not from HiveGeometry.
 *
 * Axes: x to the right as seen from the audience, y up, z towards the audience, from the point on the
 * floor under the middle of the HIVE's axle. Metres.
 */
public class HiveTiltTest {
    private static final double AXLE_UP = 1.1163, HALF = 0.04125;
    /** Tag centres across the CELL, left to right as printed. */
    private static final double[] ACROSS = {-0.1651, -0.0699, 0.0698, 0.1651};
    /** The audience CELL's tag centres from the axle, with it up: {y, z}. The scoring CELL's, down. */
    private static final double[] AUDIENCE_UP = {0.1475, 0.3333}, SCORING_DOWN = {-0.2149, -0.2944};

    private final Random random = new Random(3);
    private Limelight3A limelight;
    private LimelightCamera camera;
    private int timestamp = 0;

    @Before
    public void setUp() {
        limelight = mock(Limelight3A.class);
        HardwareMap map = mock(HardwareMap.class);
        when(map.get(eq(Limelight3A.class), anyString())).thenReturn(limelight);
        LimelightConstants.tiltSettleMs = 0;
        camera = new LimelightCamera(map, Alliance.RED);
    }

    /** A camera at (x, z), looking yaw degrees left of straight away from the audience, rocked back by rock degrees. */
    private class View {
        final double x, z, yaw, pitch;
        double noisePixels = 0;

        View(double x, double z, double yawDegrees, double rockDegrees) {
            this.x = x;
            this.z = z;
            yaw = Math.toRadians(yawDegrees);
            pitch = Math.toRadians(LimelightConstants.shootingPitch + rockDegrees);
        }

        List<Double> pixel(double[] p) {
            double dx = p[0] - x, dy = p[1] - LimelightConstants.cameraUp, dz = p[2] - z;
            double level = -Math.sin(yaw) * dx - Math.cos(yaw) * dz;
            double right = Math.cos(yaw) * dx - Math.sin(yaw) * dz;
            double depth = level * Math.cos(pitch) + dy * Math.sin(pitch);
            double down = level * Math.sin(pitch) - dy * Math.cos(pitch);
            double fx = 320 / Math.tan(Math.toRadians(54.5 / 2)), fy = 240 / Math.tan(Math.toRadians(21));
            return Arrays.asList(320 + fx * right / depth + noisePixels * random.nextGaussian(),
                    240 + fy * down / depth + noisePixels * random.nextGaussian());
        }
    }

    /** A point on one of the CELLs' stickers with the HIVE at this tilt: right and up from tag index's centre, as printed. */
    private static double[] onTag(boolean audience, int index, double right, double up, double tilt) {
        double[] centre = audience ? AUDIENCE_UP : SCORING_DOWN;
        int side = audience ? 1 : -1;
        double y = centre[0] + side * up * 0.5, z = centre[1] + side * up * Math.sqrt(0.75);
        double turn = Math.toRadians(30 - tilt);
        return new double[] {side * (ACROSS[index] + right),
                AXLE_UP + y * Math.cos(turn) - z * Math.sin(turn), y * Math.sin(turn) + z * Math.cos(turn)};
    }

    private LLResultTypes.FiducialResult tag(View view, boolean audience, int index, double tilt, boolean corners) {
        LLResultTypes.FiducialResult tag = mock(LLResultTypes.FiducialResult.class);
        int first = audience ? LimelightConstants.RED_AUDIENCE_FIRST_TAG : LimelightConstants.RED_SCORING_FIRST_TAG;
        when(tag.getFiducialId()).thenReturn(first + index);
        if (corners) {
            // From the bottom left, anticlockwise: the solver shouldn't mind where they start
            double[][] at = {{-HALF, -HALF}, {HALF, -HALF}, {HALF, HALF}, {-HALF, HALF}};
            List<List<Double>> pixels = new ArrayList<>();
            for (double[] c : at) pixels.add(view.pixel(onTag(audience, index, c[0], c[1], tilt)));
            when(tag.getTargetCorners()).thenReturn(pixels);
        }
        double[] o = onTag(audience, index, 0, 0, tilt);
        double[] up = onTag(audience, index, 0, 1, tilt), right = onTag(audience, index, 1, 0, tilt);
        double[] d = {view.x - o[0], LimelightConstants.cameraUp - o[1], view.z - o[2]};
        double r = 0, u = 0, all = 0;
        for (int i = 0; i < 3; i++) {
            r += d[i] * (right[i] - o[i]);
            u += d[i] * (up[i] - o[i]);
            all += d[i] * d[i];
        }
        Pose3D pose = new Pose3D(new Position(DistanceUnit.METER, r, -u, Math.sqrt(all - r * r - u * u), 0),
                new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0));
        when(tag.getCameraPoseTargetSpace()).thenReturn(pose);
        return tag;
    }

    private HiveReading read(LLResultTypes.FiducialResult... tags) {
        LLResult result = mock(LLResult.class);
        when(result.isValid()).thenReturn(true);
        when(result.getPipelineIndex()).thenReturn(LimelightConstants.aprilTagPipeline);
        when(result.getTimestamp()).thenReturn((double) ++timestamp);
        when(result.getFiducialResults()).thenReturn(Arrays.asList(tags));
        when(limelight.getLatestResult()).thenReturn(result);
        return camera.findHiveTilt();
    }

    private HiveReading readAudienceTags(View view, double tilt) {
        return read(tag(view, true, 0, tilt, true), tag(view, true, 1, tilt, true),
                tag(view, true, 2, tilt, true), tag(view, true, 3, tilt, true));
    }

    @Test
    public void findsTheTiltFromEitherSideOfTheHive() {
        for (double tilt : new double[] {30, 22, 10}) {
            assertEquals(tilt, readAudienceTags(new View(-0.4, 1.4, -18, 0), tilt).tiltDegrees, 0.1);
        }
        // From the scoring side, looking towards the audience, with the scoring CELL up
        View view = new View(0.3, -1.4, 168, 0);
        HiveReading reading = read(tag(view, false, 0, -30, true), tag(view, false, 1, -30, true),
                tag(view, false, 2, -30, true), tag(view, false, 3, -30, true));
        assertEquals(-30, reading.tiltDegrees, 0.1);
    }

    @Test
    public void bothCellsTagsAgreeOnTheTilt() {
        View view = new View(0.1, 1.1, 5, 0);
        assertEquals(27, read(tag(view, true, 1, 27, true), tag(view, false, 1, 27, true)).tiltDegrees, 0.1);
    }

    @Test
    public void theRobotRockingDoesNotLookLikeATip() {
        for (double rock : new double[] {-3, -1, 1, 3}) {
            assertEquals(30, readAudienceTags(new View(-0.4, 1.4, -18, rock), 30).tiltDegrees, 0.3);
        }
    }

    @Test
    public void aPoorPictureStillGivesTheRightAngle() {
        View view = new View(0.5, 1.5, 20, 1);
        view.noisePixels = 1;
        double sumSquares = 0;
        for (int i = 0; i < 200; i++) {
            double error = readAudienceTags(view, 30).tiltDegrees - 30;
            assertTrue("out by " + error, Math.abs(error) < 12);  // the other angle that nearly fits is further out
            sumSquares += error * error;
        }
        assertTrue(Math.sqrt(sumSquares / 200) < 3);
    }

    @Test
    public void withNoCornersItUsesTheTagsPoses() {
        View view = new View(-0.4, 1.4, -18, 0);
        HiveReading reading = read(tag(view, true, 0, 25, false), tag(view, true, 1, 25, false));
        assertEquals(25, reading.tiltDegrees, 0.1);
        assertTrue(reading.sdDegrees > 1);
    }

    @Test
    public void ignoresTheOtherAlliancesTagsAndNonsense() {
        LLResultTypes.FiducialResult blue = mock(LLResultTypes.FiducialResult.class);
        when(blue.getFiducialId()).thenReturn(LimelightConstants.BLUE_SCORING_FIRST_TAG);
        assertNull(read(blue));
        LLResultTypes.FiducialResult odd = mock(LLResultTypes.FiducialResult.class);
        when(odd.getFiducialId()).thenReturn(LimelightConstants.RED_AUDIENCE_FIRST_TAG);
        when(odd.getTargetCorners()).thenReturn(Arrays.asList(Arrays.asList(0.0, 0.0), Arrays.asList(600.0, 0.0),
                Arrays.asList(10.0, 400.0), Arrays.asList(500.0, 300.0)));
        assertNull(read(odd));
    }

    @Test
    public void eachImageIsOnlyWorkedOutOnce() {
        HiveReading reading = readAudienceTags(new View(-0.4, 1.4, -18, 0), 30);
        assertNotNull(reading);
        assertTrue(reading == camera.findHiveTilt());
    }
}
