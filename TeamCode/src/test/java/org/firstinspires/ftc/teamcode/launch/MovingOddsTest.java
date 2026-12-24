package org.firstinspires.ftc.teamcode.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The table of how much driving changes the chance of scoring. */
public class MovingOddsTest {
    @Test
    public void standingStillChangesNothing() {
        for (double metres = 0.8; metres < 2.01; metres += 0.1) {
            assertEquals(1.0, MovingOdds.factor(metres, 0, 0), 1e-9);
        }
    }

    @Test
    public void backingAwayCostsMoreThanDrivingAcross() {
        double away = MovingOdds.factor(1.2, -0.4, 0), across = MovingOdds.factor(1.2, 0, 0.4);
        assertTrue(away + " away, " + across + " across", away < across - 0.1);
        assertTrue(MovingOdds.factor(1.4, 0.4, 0) > 1.0);  // and driving at it helps from there
    }

    @Test
    public void fasterThanTheTableNeverScores() {
        assertEquals(0.0, MovingOdds.factor(1.2, 0.9, 0), 0);
        assertEquals(0.0, MovingOdds.factor(1.2, 0, -0.9), 0);
        assertEquals(0.0, MovingOdds.factor(1.2, Double.NaN, 0), 0);
    }

    /** Fails if the launchers, the flight model or the spreads change without running MovingOddsGenerator again. */
    @Test
    public void theTableMatchesTheGenerator() {
        for (double[] at : new double[][] {{1.0, 0, 0.4}, {1.2, -0.2, 0}, {1.2, 0.4, -0.2}, {1.6, 0, 0.4}}) {
            assertEquals(MovingOddsGenerator.percent(at[0], at[1], at[2], 1000), 100 * MovingOdds.factor(at[0], at[1], at[2]), 6);
        }
    }

    /** The simulated chances standing still are close to the BIOBUZZ sim's own (ScoreTableData). */
    @Test
    public void standingChancesMatchTheSims() {
        for (double metres : new double[] {0.91, 1.07}) {
            double y = 54.2 - metres / 0.0254;
            double sim = ScoringPosition.chanceBoth(org.firstinspires.ftc.teamcode.vision.Alliance.RED, 59.26, y);
            assertEquals(sim, MovingOddsGenerator.chance(metres, 0, 0, 0, 1000), 0.05);
        }
    }
}
