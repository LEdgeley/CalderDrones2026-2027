package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * A gamepad's light bar. Every setLedColor() sends a message to the Driver Station (the SDK sends
 * what's waiting every 50 ms), so show() can be called every loop but only sends a colour when it
 * changes, and once every RESEND_SECONDS in case a gamepad was plugged in since.
 */
public class LightBar {
    private static final double RESEND_SECONDS = 2.0;

    private final Gamepad gamepad;
    private double red = -1, green = -1, blue = -1;
    private long sentAtNanos;

    public LightBar(Gamepad gamepad) {
        this.gamepad = gamepad;
    }

    /** Red, green and blue, each 0 to 1. */
    public void show(double[] colour) {
        show(colour, System.nanoTime());
    }

    /** As show(), with the time given, so tests can control it. */
    void show(double[] colour, long nowNanos) {
        boolean same = colour[0] == red && colour[1] == green && colour[2] == blue;
        if (same && nowNanos - sentAtNanos < RESEND_SECONDS * 1e9) return;
        red = colour[0];
        green = colour[1];
        blue = colour[2];
        sentAtNanos = nowNanos;
        gamepad.setLedColor(red, green, blue, Gamepad.LED_DURATION_CONTINUOUS);
    }
}
