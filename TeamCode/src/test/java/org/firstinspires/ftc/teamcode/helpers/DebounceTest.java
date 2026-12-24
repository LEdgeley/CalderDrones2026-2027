package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class DebounceTest {
    private static final long MS = 1_000_000;
    private final Debounce debounce = new Debounce();

    private boolean at(long ms, boolean condition) {
        return debounce.becameTrue(condition, 1.0, ms * MS);
    }

    @Test
    public void aFlickerIsReportedOnce() {
        assertFalse(at(0, false));
        assertTrue(at(20, true));
        assertFalse(at(40, true));
        assertFalse(at(60, false));
        assertFalse(at(80, true));
        assertFalse(at(900, false));
        assertFalse(at(1000, true));
    }

    @Test
    public void aLongLossIsReportedAgain() {
        assertTrue(at(0, true));
        assertFalse(at(20, false));
        assertTrue(at(1100, true));
    }

    @Test
    public void resetForgetsTheLastTime() {
        assertTrue(at(0, true));
        debounce.reset();
        assertTrue(at(20, true));
    }
}
