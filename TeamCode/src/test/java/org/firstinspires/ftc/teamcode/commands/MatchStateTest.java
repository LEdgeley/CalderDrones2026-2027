package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class MatchStateTest {
    @Before
    @After
    public void clear() {
        MatchState.clear();
    }

    @Test
    public void neverSavedHasNoAge() {
        assertTrue(Double.isNaN(MatchState.ageSeconds()));
    }

    @Test
    public void savedHasASmallPositiveAge() throws InterruptedException {
        MatchState.save(Alliance.BLUE, new Pose(1, 2, 0));
        Thread.sleep(20);
        double age = MatchState.ageSeconds();
        assertTrue(age >= 0.015 && age < 5);
        assertEquals(Alliance.BLUE, MatchState.alliance());
    }

    @Test
    public void restingPoseOrIsTheFallbackUntilAnAutoSaves() {
        Pose fallback = new Pose(72, 72, 0);
        HardwareMap noPinpoint = mock(HardwareMap.class);
        assertEquals(fallback, MatchState.restingPoseOr(noPinpoint, fallback));
        Pose end = new Pose(30, 40, 1.5);
        MatchState.save(Alliance.RED, end);
        assertEquals(end, MatchState.restingPoseOr(noPinpoint, fallback));
    }

    @Test
    public void aTeleOpAfterAnAutoKeepsThePoseUpToDate() {
        MatchState.save(Alliance.RED, new Pose(40, 26, 0));
        assertEquals("where the auto finished", MatchState.description());
        Pose moved = new Pose(110, 100, 1);
        MatchState.saveFromTeleOp(Alliance.RED, moved);
        assertEquals(moved, MatchState.recentRestingPoseOr(mock(HardwareMap.class), new Pose(72, 72, 0)));
        assertEquals("where the last TeleOp stopped", MatchState.description());
    }

    @Test
    public void anOldPoseIsNotUsedUnlessAskedFor() throws InterruptedException {
        double maxAge = MatchState.maxAgeSeconds;
        try {
            MatchState.maxAgeSeconds = 0.01;
            Pose old = new Pose(40, 26, 0), fallback = new Pose(72, 72, 0);
            MatchState.save(Alliance.RED, old);
            Thread.sleep(30);
            assertFalse(MatchState.hasRecentPose());
            assertEquals(fallback, MatchState.recentRestingPoseOr(mock(HardwareMap.class), fallback));
            assertEquals(old, MatchState.restingPoseOr(mock(HardwareMap.class), fallback));
        } finally {
            MatchState.maxAgeSeconds = maxAge;
        }
    }
}
