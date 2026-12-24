package org.firstinspires.ftc.teamcode.launch;

import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.helpers.Units;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveCells;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;
import org.junit.BeforeClass;
import org.junit.Test;

/** The RPM for the point the aim is on, and what it falls back to without one. */
public class RpmTableTest {
    private static final Pose POSE = new Pose(HiveCells.RED_HIVE_X, 20, Math.PI / 2);

    private static RpmTable table;

    @BeforeClass
    public static void buildTable() {
        table = new RpmTable(LaunchModel.Launcher.POLLEN);
    }

    private static HiveTarget target(double forward, long captureNanos) {
        return new HiveTarget(HiveTarget.Cell.AUDIENCE, forward, 0, 1.48, 2, 1, 0, 1, captureNanos);
    }

    /** The table's RPM with the target this far ahead of the robot's centre, on its centre line. */
    private static double rpmAhead(double metres) {
        LaunchModel.Launcher l = LaunchModel.Launcher.POLLEN;
        return table.rpmAt(Math.hypot(metres - l.axleForward, l.axleLeft));
    }

    @Test
    public void aPointGivesTheRpmForItsDistanceFromTheAxle() {
        double[] point = {POSE.x(), POSE.y() + Units.metresToInches(1.2)};
        assertEquals(rpmAhead(1.2), table.rpmFor(point, null, Alliance.RED, POSE), 1e-6);
    }

    @Test
    public void withoutAPointItIsTheCamerasTargetThenTheNearestCell() {
        assertEquals(rpmAhead(1.2), table.rpmFor(null, target(1.2, 0), Alliance.RED, POSE), 1e-6);
        double toCell = Units.inchesToMetres(HiveCells.AUDIENCE_CELL_Y - POSE.y());
        assertEquals(rpmAhead(toCell), table.rpmFor(null, null, Alliance.RED, POSE), 1e-6);
    }

    @Test
    public void withNoDriveItIsTheCamerasTarget() {
        assertEquals(rpmAhead(1.2), table.rpmFor(null, target(1.2, 0), Alliance.RED, null), 1e-6);
    }

    /** The image was 1.5 m from the target, and the robot has driven 0.2 m closer since. */
    @Test
    public void theRpmAllowsForMovementSinceTheImage() {
        PoseHistory history = new PoseHistory();
        HiveAim aim = new HiveAim(history);
        HiveTarget seen = target(1.5, System.nanoTime());
        history.record(POSE);
        Pose now = new Pose(POSE.x(), POSE.y() + Units.metresToInches(0.2), POSE.heading());
        history.record(now);
        aim.update(Alliance.RED, seen, now);
        double rpm = table.rpmFor(aim.shotPoint(true), seen, Alliance.RED, now);
        assertEquals(rpmAhead(1.3), rpm, 1e-6);
        assertTrue(rpmAhead(1.5) - rpm > 50);  // what the camera's own distance would have asked for
    }

    @Test
    public void theTableIsKeptUntilTheFlightModelChanges() {
        double drag = LaunchModel.dragCoefficient;
        RpmTable first = RpmTable.forLauncher(LaunchModel.Launcher.POLLEN);
        assertSame(first, RpmTable.forLauncher(LaunchModel.Launcher.POLLEN));
        assertNotSame(first, RpmTable.forLauncher(LaunchModel.Launcher.NECTAR));
        try {
            LaunchModel.dragCoefficient = drag * 1.2;
            RpmTable draggier = RpmTable.forLauncher(LaunchModel.Launcher.POLLEN);
            assertTrue(draggier.rpmAt(1.5) > first.rpmAt(1.5) + 5);
        } finally {
            LaunchModel.dragCoefficient = drag;
        }
        assertEquals(first.rpmAt(1.5), RpmTable.forLauncher(LaunchModel.Launcher.POLLEN).rpmAt(1.5), 0);
    }
}
