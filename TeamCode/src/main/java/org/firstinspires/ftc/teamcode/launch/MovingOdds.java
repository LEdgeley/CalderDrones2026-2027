package org.firstinspires.ftc.teamcode.launch;

/**
 * How much driving changes the chance of scoring, with MovingShot's allowance for it. Even aimed
 * perfectly, the robot's velocity changes the angle the ball comes down at, and so how much error the
 * CELL's opening forgives: backing away costs the most, driving sideways costs some from further out,
 * and driving at the CELL helps from further out but not from close in.
 *
 * The numbers (MovingOddsData) are worked out offline by MovingOddsGenerator, in the tests, from many
 * simulated shots with the launchers' and the aim's errors. Those errors are estimates until the real
 * launchers are measured. Here it's a table lookup, interpolated, so it's cheap enough for every loop.
 */
final class MovingOdds {
    static final double MIN_DISTANCE = 0.8, DISTANCE_STEP = 0.2;
    static final int DISTANCES = 7;
    /** The fastest the table goes to, towards, away or across (m/s). */
    static final double MAX_SPEED = 0.8;
    static final double SPEED_STEP = 0.2;
    static final int SPEEDS = 9;

    private MovingOdds() {
    }

    /**
     * What to multiply the standing chance by. Over 1 means moving helps. 0 if it's faster than the table goes.
     *
     * @param distance from the robot's centre to the CELL's target point (m)
     * @param approach speed towards that point (m/s, negative when backing away)
     * @param right    speed across it, to the right as the robot faces it (m/s)
     */
    static double factor(double distance, double approach, double right) {
        if (!(Math.abs(approach) <= MAX_SPEED && Math.abs(right) <= MAX_SPEED)) return 0.0;
        double d = clamp((distance - MIN_DISTANCE) / DISTANCE_STEP, DISTANCES - 1);
        double a = clamp((approach + MAX_SPEED) / SPEED_STEP, SPEEDS - 1);
        double r = clamp((right + MAX_SPEED) / SPEED_STEP, SPEEDS - 1);
        int d0 = Math.min((int) d, DISTANCES - 2), a0 = Math.min((int) a, SPEEDS - 2), r0 = Math.min((int) r, SPEEDS - 2);
        double sum = 0.0;
        for (int k = 0; k < 8; k++) {
            int i = k & 1, j = k >> 1 & 1, m = k >> 2;
            double weight = (i == 1 ? d - d0 : 1 - d + d0) * (j == 1 ? a - a0 : 1 - a + a0) * (m == 1 ? r - r0 : 1 - r + r0);
            sum += weight * MovingOddsData.PERCENT[((d0 + i) * SPEEDS + a0 + j) * SPEEDS + r0 + m];
        }
        return sum / 100.0;
    }

    private static double clamp(double v, double max) {
        return Math.max(0.0, Math.min(max, v));
    }
}
