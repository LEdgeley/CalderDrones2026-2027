package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

/**
 * An auto's best idea of which of our CELLs is up, including when the camera can't see the HIVE. It
 * starts from the match's set-up, takes the camera's word whenever HiveTracker has confirmed a CELL up,
 * and swaps over once the camera sees the HIVE tipping. Call update() every loop.
 */
class UpCell {
    /** Neither CELL up for this long is a tip (one takes over 3 s), not a few bad images. */
    static final double TIPPING_SECONDS = 0.3;

    private HiveTarget.Cell up;
    /** Whether up has been confirmed since the last tip, so that neither being up means a new one. */
    private boolean armed = false;
    private double neitherSince = Double.NaN;
    private double tipSeconds = Double.NaN;

    UpCell(HiveTarget.Cell start) {
        up = start;
    }

    void update(HiveTracker.Status audience, HiveTracker.Status scoring, double nowSeconds) {
        if (audience == HiveTracker.Status.UP) {
            confirm(HiveTarget.Cell.AUDIENCE, nowSeconds);
        } else if (scoring == HiveTracker.Status.UP) {
            confirm(HiveTarget.Cell.SCORING, nowSeconds);
        } else if (audience == HiveTracker.Status.DOWN && scoring == HiveTracker.Status.DOWN) {
            if (Double.isNaN(neitherSince)) neitherSince = nowSeconds;
            if (armed && nowSeconds - neitherSince >= TIPPING_SECONDS) assumeTipped(neitherSince);
            return;
        }
        neitherSince = Double.NaN;
    }

    private void confirm(HiveTarget.Cell cell, double nowSeconds) {
        if (up != cell) {
            // It tipped while the camera couldn't see it, or didn't go right over after all
            up = cell;
            tipSeconds = nowSeconds;
        }
        armed = true;
    }

    /** The HIVE tipped then (or must have done, though the camera didn't see it). */
    void assumeTipped(double atSeconds) {
        up = other(up);
        tipSeconds = atSeconds;
        armed = false;
    }

    HiveTarget.Cell get() {
        return up;
    }

    /** When it last changed, or NaN if it hasn't. */
    double lastTipSeconds() {
        return tipSeconds;
    }

    private static HiveTarget.Cell other(HiveTarget.Cell cell) {
        return cell == HiveTarget.Cell.AUDIENCE ? HiveTarget.Cell.SCORING : HiveTarget.Cell.AUDIENCE;
    }
}
