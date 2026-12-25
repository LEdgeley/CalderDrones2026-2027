package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.firstinspires.ftc.teamcode.vision.HiveTarget.Cell.AUDIENCE;
import static org.firstinspires.ftc.teamcode.vision.HiveTarget.Cell.SCORING;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.DOWN;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.UNSURE;
import static org.firstinspires.ftc.teamcode.vision.HiveTracker.Status.UP;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Which CELL Improved Auto takes to be up. */
public class UpCellTest {
    private final UpCell cell = new UpCell(AUDIENCE);

    @Test
    public void startsFromTheSetUpAndKeepsItWhileNothingIsSeen() {
        cell.update(UNSURE, UNSURE, 5);
        assertEquals(AUDIENCE, cell.get());
        assertTrue(Double.isNaN(cell.lastTipSeconds()));
    }

    @Test
    public void swapsOnceTheHiveIsSeenTippingForLongEnough() {
        cell.update(UP, DOWN, 1);
        cell.update(DOWN, DOWN, 2);
        assertEquals(AUDIENCE, cell.get());
        cell.update(DOWN, DOWN, 2 + UpCell.TIPPING_SECONDS + 0.01);
        assertEquals(SCORING, cell.get());
        assertEquals(2, cell.lastTipSeconds(), 1e-9);
        // Still going over: that's the same tip
        cell.update(DOWN, DOWN, 4);
        assertEquals(SCORING, cell.get());
        cell.update(DOWN, UP, 6);
        assertEquals(2, cell.lastTipSeconds(), 1e-9);
    }

    @Test
    public void aFewBadImagesAreNotATip() {
        cell.update(UP, DOWN, 1);
        cell.update(DOWN, DOWN, 2);
        cell.update(UP, DOWN, 2.1);
        cell.update(DOWN, DOWN, 2.5);
        assertEquals(AUDIENCE, cell.get());
    }

    @Test
    public void takesTheCamerasWordOverItsOwn() {
        cell.assumeTipped(3);
        assertEquals(SCORING, cell.get());
        cell.update(UP, DOWN, 4);
        assertEquals(AUDIENCE, cell.get());
    }
}
