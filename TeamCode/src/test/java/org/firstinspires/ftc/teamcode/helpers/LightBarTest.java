package org.firstinspires.ftc.teamcode.helpers;

import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Test;

public class LightBarTest {
    private static final long MS = 1_000_000L;
    private final Gamepad gamepad = mock(Gamepad.class);
    private final LightBar light = new LightBar(gamepad);

    @Test
    public void aColourIsSentOnceUntilItChanges() {
        for (int i = 0; i < 50; i++) light.show(new double[] {1, 0, 0}, i * 20 * MS);
        verify(gamepad, times(1)).setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        light.show(new double[] {0, 1, 0}, 1000 * MS);
        verify(gamepad, times(1)).setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        light.show(new double[] {1, 0, 0}, 1020 * MS);
        verify(gamepad, times(2)).setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
    }

    @Test
    public void itIsSentAgainNowAndThenForAGamepadPluggedInLater() {
        for (int i = 0; i <= 250; i++) light.show(new double[] {0, 0, 1}, i * 20 * MS);  // 5 s
        verify(gamepad, times(3)).setLedColor(anyDouble(), anyDouble(), anyDouble(), anyInt());
    }
}
