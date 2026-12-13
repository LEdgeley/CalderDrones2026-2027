package org.firstinspires.ftc.teamcode.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * The intake's stow / deploy / reject rules and its pickup detection, with mocked hardware and a
 * fake clock. The settings are set here rather than taken from the placeholders in Intake, so
 * tuning those on the robot doesn't break the tests.
 */
public class IntakeTest {
    private double[] saved;
    private DcMotorEx motor;
    private Servo left, right;
    private Intake intake;
    private final double[] now = {0.0};

    @Before
    public void setUp() {
        saved = new double[]{Intake.leftStowedPosition, Intake.leftDeployedPosition,
                Intake.rightStowedPosition, Intake.rightDeployedPosition, Intake.inPower,
                Intake.rejectPower, Intake.countsPerRev, Intake.pickupDropPercent,
                Intake.pickupHoldMs, Intake.startupIgnoreMs, Intake.baselineTimeConstantSeconds};
        Intake.leftStowedPosition = 0.1;
        Intake.leftDeployedPosition = 0.9;
        Intake.rightStowedPosition = 0.8;
        Intake.rightDeployedPosition = 0.2;
        Intake.inPower = 1.0;
        Intake.rejectPower = 0.7;
        Intake.countsPerRev = 28;
        Intake.pickupDropPercent = 15;
        Intake.pickupHoldMs = 40;
        Intake.startupIgnoreMs = 300;
        Intake.baselineTimeConstantSeconds = 0.3;

        motor = mock(DcMotorEx.class);
        left = mock(Servo.class);
        right = mock(Servo.class);
        HardwareMap map = mock(HardwareMap.class);
        when(map.get(DcMotorEx.class, "IntakeMotor")).thenReturn(motor);
        when(map.get(Servo.class, "IntakeServoLeft")).thenReturn(left);
        when(map.get(Servo.class, "IntakeServoRight")).thenReturn(right);
        intake = new Intake(map, () -> now[0]);
    }

    @After
    public void restoreSettings() {
        Intake.leftStowedPosition = saved[0];
        Intake.leftDeployedPosition = saved[1];
        Intake.rightStowedPosition = saved[2];
        Intake.rightDeployedPosition = saved[3];
        Intake.inPower = saved[4];
        Intake.rejectPower = saved[5];
        Intake.countsPerRev = saved[6];
        Intake.pickupDropPercent = saved[7];
        Intake.pickupHoldMs = saved[8];
        Intake.startupIgnoreMs = saved[9];
        Intake.baselineTimeConstantSeconds = saved[10];
    }

    /** Move the clock on and run update() with the motor at this RPM. */
    private void step(double seconds, double rpm) {
        now[0] += seconds;
        when(motor.getVelocity()).thenReturn(rpm * 28 / 60);
        intake.update();
    }

    @Test
    public void startsStowed() {
        verify(left).setPosition(0.1);
        verify(right).setPosition(0.8);
        assertEquals(Intake.State.STOWED, intake.getState());
        assertEquals("", intake.missingDevices());
    }

    @Test
    public void cannotDeployOrRejectUntilTheOpModeHasStarted() {
        intake.deploy();
        intake.reject();
        assertEquals(Intake.State.STOWED, intake.getState());
        verify(left, never()).setPosition(0.9);
        verify(motor, never()).setPower(1.0);
    }

    @Test
    public void deployingSwingsTheArmsOutAndStartsTheMotor() {
        intake.allowDeploy();
        intake.deploy();
        verify(left).setPosition(0.9);
        verify(right).setPosition(0.2);
        verify(motor).setPower(1.0);
        assertTrue(intake.isDeployed());
    }

    @Test
    public void stowingStopsTheMotorAndTucksTheArmsIn() {
        intake.allowDeploy();
        intake.deploy();
        clearInvocations(left, right, motor);
        intake.stow();
        verify(motor).setPower(0);
        verify(left).setPosition(0.1);
        verify(right).setPosition(0.8);
        assertFalse(intake.isDeployed());
    }

    @Test
    public void rejectingRunsTheMotorBackwardsWithTheArmsOut() {
        intake.allowDeploy();
        intake.reject();
        verify(motor).setPower(-0.7);
        verify(left).setPosition(0.9);
        assertTrue(intake.isRejecting());
        assertTrue(intake.isDeployed());
    }

    @Test
    public void aSustainedDipInSpeedIsAPickup() {
        intake.allowDeploy();
        intake.deploy();
        step(0.35, 300);   // past the startup time: the baseline starts here
        for (int i = 0; i < 10; i++) step(0.02, 300);
        assertFalse(intake.hasPickedUp());
        step(0.02, 200);   // a third slower: the dip starts
        assertFalse(intake.hasPickedUp());
        step(0.02, 200);
        step(0.02, 200);   // held for 40 ms
        assertTrue(intake.hasPickedUp());
    }

    @Test
    public void aShortBlipIsNotAPickup() {
        intake.allowDeploy();
        intake.deploy();
        step(0.35, 300);
        for (int i = 0; i < 10; i++) step(0.02, 300);
        step(0.02, 200);
        step(0.02, 300);   // back up before pickupHoldMs
        step(0.02, 200);
        step(0.02, 300);
        assertFalse(intake.hasPickedUp());
    }

    @Test
    public void theSlowStartIsIgnored() {
        intake.allowDeploy();
        intake.deploy();
        // Speeding up from rest: well under any later speed, but inside startupIgnoreMs
        for (int i = 0; i < 14; i++) step(0.02, 20 * i);
        assertFalse(intake.hasPickedUp());
        assertTrue(Double.isNaN(intake.getBaselineRpm()));
    }

    @Test
    public void deployingAgainClearsAPickup() {
        intake.allowDeploy();
        intake.deploy();
        step(0.35, 300);
        step(0.02, 200);
        step(0.02, 200);
        step(0.02, 200);
        assertTrue(intake.hasPickedUp());
        intake.deploy();
        assertFalse(intake.hasPickedUp());
    }

    @Test
    public void aMissingMotorAndServosAreReportedAndNothingCrashes() {
        Intake bare = new Intake(mock(HardwareMap.class), () -> now[0]);
        assertEquals("\"IntakeMotor\", \"IntakeServoLeft\", \"IntakeServoRight\"", bare.missingDevices());
        bare.allowDeploy();
        bare.deploy();
        bare.update();
        bare.reject();
        bare.stow();
        assertFalse(bare.hasPickedUp());
    }
}
