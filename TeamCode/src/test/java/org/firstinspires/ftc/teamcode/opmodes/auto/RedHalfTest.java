package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.launch.ScoringPosition;
import org.firstinspires.ftc.teamcode.launch.ShotQuality;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.junit.Test;

/** Improved Auto's places and paths keep the whole robot off blue's half and clear of the HIVE's legs. */
public class RedHalfTest {
    private static final Pose[] SPOTS = {ImprovedAuto.FIRST_SPOT, ImprovedAuto.AUDIENCE_SPOT, ImprovedAuto.CORNER_SPOT, ImprovedAuto.SCORING_SPOT,
            ImprovedAuto.LOW_CORNER_SPOT, ImprovedAuto.FAR_SCORING_SPOT, ImprovedAuto.AUDIENCE_LOOK,
            ImprovedAuto.PARK_SPOTS[0], ImprovedAuto.PARK_SPOTS[1], ImprovedAuto.SCORING_LOOK,
            ImprovedAuto.SCORING_WALL_FLOWER, ImprovedAuto.RED_WALL_FLOWER};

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
            for (PartnerPlan.Start start : PartnerPlan.Start.values()) {
                if (start != PartnerPlan.Start.NONE) assertPathClear(start.pose, from);
            }
            for (Pose to : SPOTS) if (from != to) assertPathClear(from, to);
        }
    }

    @Test
    public void everyDriveMissesAPartnerStandingAtTheRedWall() {
        PartnerPlan.partnerStart = PartnerPlan.Start.RED_WALL_MIDDLE;
        PartnerPlan.partnerMoves = false;
        try {
            double theirSide = PartnerPlan.partnerStart.pose.x() + RedHalf.frontReach;
            for (Pose from : SPOTS) {
                for (Pose to : SPOTS) {
                    if (from == to) continue;
                    assertPathClear(from, to);
                    Path path = RedHalf.path(from, to);
                    for (int i = 0; i <= 200; i++) {
                        Pose at = path.get(i / 200.0);
                        for (double[] corner : RedHalf.corners(at, false)) {
                            assertTrue("from " + from + " to " + to + " hits them at " + at,
                                    corner[0] > theirSide - 0.25 || corner[1] < 63.25 || corner[1] > 80.75);
                        }
                    }
                }
            }
        } finally {
            PartnerPlan.clear();
        }
    }

    @Test
    public void drivesFromAnywhereAHuntCouldEndAreClear() {
        for (double x = 14; x <= 54; x += 5) {
            for (double y = 107; y <= 132; y += 5) {
                for (double degrees = 0; degrees < 360; degrees += 45) {
                    Pose from = pose(x, y, degrees);
                    if (!RedHalf.isClear(from, true)) continue;
                    assertPathClear(from, ImprovedAuto.CORNER_SPOT);
                    for (Pose spot : ImprovedAuto.PARK_SPOTS) {
                        assertPathClear(from, pose(spot.x(), spot.y(), degrees));
                        assertPathClear(from, pose(ImprovedAuto.PARK_BACK_OUT_X, spot.y(), degrees));
                    }
                }
            }
        }
    }

    @Test
    public void theShortestPathWorksInAnyDirection() {
        Pose to = ImprovedAuto.CORNER_SPOT;
        for (double degrees = 0; degrees < 360; degrees += 15) {
            double angle = Math.toRadians(degrees);
            Pose from = new Pose(to.x() + RedHalf.SHORTEST_PATH * Math.cos(angle),
                    to.y() + RedHalf.SHORTEST_PATH * Math.sin(angle), to.heading() + 1);
            RedHalf.path(from, to);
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
    public void theParkingSpotsAreParkedWhicheverWayItFaces() {
        for (Pose spot : ImprovedAuto.PARK_SPOTS) {
            for (double degrees = 0; degrees < 360; degrees += 15) {
                assertTrue(RedHalf.isParked(pose(spot.x(), spot.y(), degrees)));
            }
        }
        assertTrue(RedHalf.isParked(ImprovedAuto.CORNER_SPOT));
        assertTrue(RedHalf.isParked(ImprovedAuto.LOW_CORNER_SPOT));
        assertFalse(RedHalf.isParked(ImprovedAuto.SCORING_LOOK));
        assertFalse(RedHalf.isParked(ImprovedAuto.RED_WALL_FLOWER));
    }

    @Test
    public void theParkingSpotsAreClearOfTheWallWhicheverWayItFaces() {
        for (Pose spot : ImprovedAuto.PARK_SPOTS) {
            for (double degrees = 0; degrees < 360; degrees += 15) {
                assertFalse(RedHalf.isAtWall(pose(spot.x(), spot.y(), degrees)));
            }
        }
        assertFalse(RedHalf.isAtWall(ImprovedAuto.CORNER_SPOT));
        assertTrue(RedHalf.isAtWall(pose(RedHalf.backReach, 110, 0)));
        assertTrue(RedHalf.isAtWall(pose(12, 110, 45)));
    }

    @Test
    public void goingFromOneParkingSpotToTheOtherIsAStraightLine() {
        for (double y = 97; y <= 131; y += 2) {  // from wherever the first was blocked
            Pose from = pose(ImprovedAuto.PARK_BACK_OUT_X, y, 90);
            for (Pose spot : ImprovedAuto.PARK_SPOTS) {
                assertEquals(2, RedHalf.route(from, pose(ImprovedAuto.PARK_BACK_OUT_X, spot.y(), 90)).length);
                assertEquals(2, RedHalf.route(from, spot).length);
            }
        }
    }

    @Test
    public void theCornerSpotIsACleanShot() {
        Pose spot = ImprovedAuto.CORNER_SPOT;
        assertEquals(ShotQuality.LIKELY, ScoringPosition.grade(ScoringPosition.chanceBoth(Alliance.RED, spot.x(), spot.y())));
    }

    @Test
    public void theOtherParkedSpotIsAFairShot() {
        Pose spot = ImprovedAuto.LOW_CORNER_SPOT;
        assertTrue(ScoringPosition.chanceBoth(Alliance.RED, spot.x(), spot.y()) > 0.85);
    }

    @Test
    public void everyStartIsOnOurSideAndClearOfTheLoadingZone() {
        for (PartnerPlan.Start start : PartnerPlan.Start.values()) {
            if (start == PartnerPlan.Start.NONE) continue;
            assertTrue(start.label, RedHalf.isClear(start.pose, false));
            assertFalse(start.label, RedHalf.isParked(start.pose));
        }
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
