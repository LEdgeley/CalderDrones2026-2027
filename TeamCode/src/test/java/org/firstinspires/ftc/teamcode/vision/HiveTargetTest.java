package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class HiveTargetTest {
    private static HiveTarget at(double x, double y) {
        return new HiveTarget(HiveTarget.Cell.SCORING, x, y, 1.0, 2, 1, 0, 1, 0);
    }

    @Test
    public void bearingIsPositiveToTheLeft() {
        assertEquals(Math.atan2(0.4, 1.5), at(1.5, 0.4).bearing(), 1e-12);
        assertEquals(-Math.PI / 4, at(1.0, -1.0).bearing(), 1e-12);
    }

    @Test
    public void distances() {
        HiveTarget t = at(3, 4);
        assertEquals(5, t.horizontalDistance(), 1e-12);
        assertEquals(Math.hypot(2, 5), t.horizontalDistanceFrom(1, -1), 1e-12);
    }
}
