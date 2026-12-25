package org.firstinspires.ftc.teamcode.vision;

import static org.firstinspires.ftc.teamcode.vision.HiveTarget.Cell.AUDIENCE;
import static org.firstinspires.ftc.teamcode.vision.HiveTarget.Cell.SCORING;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.DOWN;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.UNSURE;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.UP;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

/** Images at 50 a second, each with some error in its tilt. */
public class HiveTrackerTest {
    private static final double IMAGE_SECONDS = 0.02, TIP_SECONDS = 3.7;

    private final HiveTracker tracker = new HiveTracker();
    private final Random random = new Random(1);
    private double now = 100;
    private long frame = 0;
    private double noise = 0.7;

    private void see(double tilt) {
        now += IMAGE_SECONDS;
        long nanos = (long) (now * 1e9);
        tracker.update(new HiveReading(tilt + noise * random.nextGaussian(), noise, ++frame, nanos), nanos);
    }

    private void seeFor(double seconds, double tilt) {
        for (double t = 0; t < seconds; t += IMAGE_SECONDS) see(tilt);
    }

    private void seeNothingFor(double seconds) {
        for (double t = 0; t < seconds; t += IMAGE_SECONDS) {
            now += IMAGE_SECONDS;
            tracker.update(null, (long) (now * 1e9));
        }
    }

    /** The tilt this long into a tip from the audience CELL up: slow at each end, as the sim's is. */
    private static double tipping(double seconds) {
        double f = Math.min(1, seconds / TIP_SECONDS);
        return 30 - 60 * f * f * (3 - 2 * f);
    }

    @Test
    public void nothingIsKnownUntilItIsSeen() {
        assertEquals(UNSURE, tracker.status(AUDIENCE));
        assertEquals(UNSURE, tracker.status(SCORING));
        assertNull(tracker.lastSeenUp());
    }

    @Test
    public void confirmsWhicheverCellIsUpWithinHalfASecond() {
        seeFor(0.4, 30);
        assertEquals(UP, tracker.status(AUDIENCE));
        assertEquals(DOWN, tracker.status(SCORING));
        tracker.reset();
        seeFor(0.4, -30);
        assertEquals(UP, tracker.status(SCORING));
        assertEquals(DOWN, tracker.status(AUDIENCE));
    }

    @Test
    public void turningAwayIsNotATip() {
        seeFor(1, 30);
        seeNothingFor(0.2);
        assertEquals(UP, tracker.status(AUDIENCE));
        seeNothingFor(5);
        assertEquals(UNSURE, tracker.status(AUDIENCE));
        assertEquals(AUDIENCE, tracker.lastSeenUp());
        seeFor(0.4, 30);
        assertEquals(UP, tracker.status(AUDIENCE));
    }

    @Test
    public void noticesATipWithinASecond() {
        seeFor(2, 30);
        double t = 0;
        while (tracker.status(AUDIENCE) == UP && t < TIP_SECONDS) see(tipping(t += IMAGE_SECONDS));
        assertEquals(DOWN, tracker.status(AUDIENCE));
        assertTrue("noticed after " + t + " s", t < 1.0);
        assertNull(tracker.lastSeenUp());
    }

    @Test
    public void neitherCellIsUpUntilTheTipHasFinished() {
        seeFor(1, 30);
        double confirmed = Double.NaN;
        boolean noticed = false;
        for (double t = 0; t < TIP_SECONDS + 1; t += IMAGE_SECONDS) {
            see(tipping(t));
            noticed |= tracker.status(AUDIENCE) == DOWN;
            if (noticed) assertEquals("at " + t, DOWN, tracker.status(AUDIENCE));
            if (Double.isNaN(confirmed) && tracker.status(SCORING) == UP) confirmed = t;
        }
        assertTrue("confirmed at " + confirmed, confirmed > 0.85 * TIP_SECONDS && confirmed < TIP_SECONDS + 0.5);
    }

    @Test
    public void aTipThatGoesOutOfSightLeavesItUnsure() {
        seeFor(1, 30);
        for (double t = 0; t < 1.5; t += IMAGE_SECONDS) see(tipping(t));
        assertEquals(DOWN, tracker.status(AUDIENCE));
        seeNothingFor(1);
        assertEquals(UNSURE, tracker.status(AUDIENCE));
        assertNull(tracker.lastSeenUp());
        // Driving round to the CELL that came up: never DOWN there, which would cancel a queued launch
        for (int i = 0; i < 25; i++) {
            see(-30);
            assertTrue(tracker.status(SCORING) != DOWN);
        }
        assertEquals(UP, tracker.status(SCORING));
    }

    @Test
    public void aPartnersTipWhileAwayIsSeenOnReturning() {
        seeFor(1, 30);
        seeNothingFor(10);
        assertEquals(UNSURE, tracker.status(SCORING));
        seeFor(0.4, -30);
        assertEquals(UP, tracker.status(SCORING));
        assertEquals(DOWN, tracker.status(AUDIENCE));
    }

    @Test
    public void comingBackMidTipIsDownNotUp() {
        for (double t = 1.2; t < 2.5; t += IMAGE_SECONDS) {
            see(tipping(t));
            assertTrue(tracker.status(AUDIENCE) != UP && tracker.status(SCORING) != UP);
        }
        assertEquals(DOWN, tracker.status(AUDIENCE));
        assertEquals(DOWN, tracker.status(SCORING));
    }

    @Test
    public void aStillHiveNeverLooksLikeATip() {
        noise = 2;
        seeFor(1, 30);
        for (int i = 0; i < 50 * 150; i++) {
            see(30);
            assertEquals("image " + i, UP, tracker.status(AUDIENCE));
        }
    }

    @Test
    public void oneBadImageIsNotATip() {
        seeFor(1, 30);
        see(-10);
        assertEquals(UP, tracker.status(AUDIENCE));
        see(30);
        see(30);
        assertEquals(UP, tracker.status(AUDIENCE));
    }

    @Test
    public void theSameImageAgainOrAnUncertainOneCountsForNothing() {
        long nanos = (long) 100e9;
        for (int i = 0; i < 20; i++) tracker.update(new HiveReading(30, 1, 7, nanos), nanos + i * 20_000_000L);
        assertEquals(UNSURE, tracker.status(AUDIENCE));
        for (int i = 0; i < 50; i++) tracker.update(new HiveReading(30, 10, 8 + i, nanos), nanos);
        assertEquals(UNSURE, tracker.status(AUDIENCE));
    }
}
