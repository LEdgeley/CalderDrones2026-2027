package org.firstinspires.ftc.teamcode.helpers;

/** Reports when a condition becomes true, ignoring one that only went false for a moment. */
public class Debounce {
    private long lastTrueNanos;
    private boolean everTrue = false;

    /**
     * Call every loop.
     *
     * @return true if the condition is true now and hasn't been for at least quietSeconds
     */
    public boolean becameTrue(boolean condition, double quietSeconds, long nowNanos) {
        if (!condition) return false;
        boolean fresh = !everTrue || (nowNanos - lastTrueNanos) / 1e9 >= quietSeconds;
        everTrue = true;
        lastTrueNanos = nowNanos;
        return fresh;
    }

    /** Forget that it was ever true, so the next time counts however soon it is. */
    public void reset() {
        everTrue = false;
    }
}
