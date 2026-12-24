package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertArrayEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class FieldPointsTest {
    @Test
    public void facingAlongXForwardIsXAndLeftIsY() {
        assertArrayEquals(new double[]{10 + 1 / 0.0254, 20 + 0.5 / 0.0254},
                FieldPoints.fromRobot(new Pose(10, 20, 0), 1.0, 0.5), 1e-9);
    }

    @Test
    public void facingAlongYForwardIsYAndLeftIsMinusX() {
        assertArrayEquals(new double[]{10 - 0.5 / 0.0254, 20 + 1 / 0.0254},
                FieldPoints.fromRobot(new Pose(10, 20, Math.PI / 2), 1.0, 0.5), 1e-9);
    }
}
