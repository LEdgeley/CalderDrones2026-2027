package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.junit.Test;

/** Improved Auto's places and paths keep the whole robot off blue's half and clear of the HIVE's legs. */
public class RedHalfTest {
    private static final Pose[] SPOTS = {ImprovedAuto.FIRST_SPOT, ImprovedAuto.AUDIENCE_SPOT, ImprovedAuto.SCORING_SPOT,
            ImprovedAuto.PARK_SPOT, ImprovedAuto.SECOND_LOOK, ImprovedAuto.SCORING_WALL_FLOWER, ImprovedAuto.RED_WALL_FLOWER};

    private static Pose pose(double x, double y, double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }

    private static void assertPathClear(Pose from, Pose to) {
        Path path = RedHalf.path(from, to);
        for (int i = 0; i <= 200; i++) {
            Pose at = path.get(i / 200.0);
            assertTrue("from " + from + " to " + to + " goes through " + at, RedHalf.isClear(at, false));
        }
    }

    @Test
    public void everySpotIsClearWithTheIntakeOut() {
        for (Pose spot : SPOTS) assertTrue(spot.toString(), RedHalf.isClear(spot, true));
    }

    @Test
    public void everyDriveBetweenSpotsIsClear() {
        for (Pose from : SPOTS) {
            assertPathClear(ImprovedAuto.START, from);
            for (Pose to : SPOTS) if (from != to) assertPathClear(from, to);
        }
    }

    @Test
    public void drivesFromAnywhereAHuntCouldEndAreClear() {
        for (double x = 14; x <= 54; x += 5) {
            for (double y = 12; y <= 37; y += 5) {
                for (double degrees = 0; degrees < 360; degrees += 45) {
                    Pose from = pose(x, y, degrees);
                    if (!RedHalf.isClear(from, true)) continue;
                    for (Pose to : new Pose[] {ImprovedAuto.SECOND_LOOK, ImprovedAuto.AUDIENCE_SPOT,
                            ImprovedAuto.SCORING_SPOT, pose(20, 110, degrees)}) {
                        assertPathClear(from, to);
                    }
                }
            }
        }
    }

    @Test
    public void reachCountsTheCornersAndTheIntake() {
        assertEquals(50 + RedHalf.frontReach, RedHalf.reachX(pose(50, 20, 0), false), 1e-6);
        assertEquals(50 + RedHalf.frontReachDeployed, RedHalf.reachX(pose(50, 20, 0), true), 1e-6);
        assertEquals(50 + Math.sqrt(0.5) * (RedHalf.frontReach + RedHalf.halfWidth),
                RedHalf.reachX(pose(50, 20, 45), false), 1e-6);
    }

    @Test
    public void theShootingSpotInTheLoadingZoneIsParked() {
        assertTrue(RedHalf.isParked(ImprovedAuto.PARK_SPOT));
        assertFalse(RedHalf.isParked(ImprovedAuto.SCORING_SPOT));
        assertFalse(RedHalf.isParked(ImprovedAuto.RED_WALL_FLOWER));
    }

    @Test
    public void ballsThatWouldTakeItOverTheLineAreLeftAlone() {
        CollectAssist.BallCost cost = RedHalf.costGoingOnTo(28, 34);
        Pose robot = ImprovedAuto.FIRST_SPOT;
        assertTrue(cost.of(robot, 50, 30) < Double.POSITIVE_INFINITY);
        assertEquals(Double.POSITIVE_INFINITY, cost.of(robot, 80, 30), 0);  // on blue's half
        assertEquals(Double.POSITIVE_INFINITY, cost.of(robot, 68, 16), 0);  // on red's, but the robot wouldn't fit
        assertEquals(Double.POSITIVE_INFINITY, cost.of(robot, 54, 60), 0);  // under the HIVE
        assertEquals(Double.POSITIVE_INFINITY, cost.of(pose(28, 34, 90), 4, 48), 0);  // in the FLOWER
        assertEquals(Double.POSITIVE_INFINITY, cost.of(pose(28, 34, 90), 3, 3), 0);  // in the corner
    }

    @Test
    public void ballsOnTheWayArePreferred() {
        CollectAssist.BallCost cost = RedHalf.costGoingOnTo(28, 34);
        Pose robot = pose(50, 14, 135);
        assertTrue(cost.of(robot, 38, 24) < cost.of(robot, 50, 26));
    }
}
