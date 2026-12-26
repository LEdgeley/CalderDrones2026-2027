package org.firstinspires.ftc.teamcode.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.atMost;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.List;

/**
 * The intake's stow / deploy / reject rules and its pickup detection, with mocked hardware and a
 * fake clock. The settings are set here rather than taken from the placeholders in Intake, so
 * tuning those on the robot doesn't break the tests.
 */
public class IntakeTest {
    private double[] saved;
    private DcMotorEx motor;
    private Servo left, right;
    private VoltageSensor battery;
    private Intake intake;
    private final double[] now = {0.0};

    @Before
    public void setUp() throws Exception {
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
        battery = mock(VoltageSensor.class);
        when(battery.getVoltage()).thenReturn(12.0);
        HardwareMap map = hardwareMapWith(Collections.singletonList(battery));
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

    /** A hardware map with these battery sensors and nothing else. */
    private static HardwareMap hardwareMapWith(List<VoltageSensor> batteries) throws Exception {
        HardwareMap map = mock(HardwareMap.class);
        @SuppressWarnings("unchecked")
        HardwareMap.DeviceMapping<VoltageSensor> sensors = mock(HardwareMap.DeviceMapping.class);
        when(sensors.iterator()).thenAnswer(i -> batteries.iterator());
        java.lang.reflect.Field field = HardwareMap.class.getField("voltageSensor");
        field.setAccessible(true);
        field.set(map, sensors);
        return map;
    }

    /** As step(), with the battery at this voltage. */
    private void step(double seconds, double rpm, double volts) {
        when(battery.getVoltage()).thenReturn(volts);
        step(seconds, rpm);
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
    public void aTeleOpsArmsDontMoveUntilStart() throws Exception {
        clearInvocations(left, right);
        HardwareMap map = hardwareMapWith(Collections.singletonList(battery));
        when(map.get(Servo.class, "IntakeServoLeft")).thenReturn(left);
        when(map.get(Servo.class, "IntakeServoRight")).thenReturn(right);
        Intake teleOps = Intake.forTeleOp(map);
        teleOps.deploy();
        teleOps.stow();
        verify(left, never()).setPosition(anyDouble());
        verify(right, never()).setPosition(anyDouble());

        teleOps.allowDeploy();
        verify(left).setPosition(0.1);
        verify(right).setPosition(0.8);
        assertEquals(Intake.State.STOWED, teleOps.getState());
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
    public void aBatteryRecoveringAsTheBallGoesInDoesNotHideThePickup() {
        // From the simulator's log of an auto-collect, every 50 ms: the rollers' speed (mm/s, which does
        // for an RPM here) and the battery, which recovers as the robot slows onto the ball
        double[] speeds = {1650, 1680, 1700, 1710, 1730, 1740, 1750, 1760, 1620, 1490, 1420, 1380, 1630};
        double[] volts = {11.24, 11.37, 11.44, 11.51, 11.59, 11.63, 11.72, 11.78, 12.74, 12.61, 12.62, 12.61, 12.75};
        int ballAt = 8;  // the first reading with the ball on the rollers
        intake.allowDeploy();
        intake.deploy();
        step(0.30, speeds[0], volts[0]);
        for (int i = 1; i < speeds.length; i++) {
            step(0.025, (speeds[i - 1] + speeds[i]) / 2, (volts[i - 1] + volts[i]) / 2);
            step(0.025, speeds[i], volts[i]);
            if (i < ballAt) assertFalse(intake.hasPickedUp());
        }
        assertTrue(intake.hasPickedUp());
    }

    @Test
    public void theMotorSlowingWithTheBatteryIsNotAPickup() {
        intake.allowDeploy();
        intake.deploy();
        step(0.35, 325, 13);
        for (int i = 0; i < 10; i++) step(0.02, 325, 13);
        // The robot sets off: the battery sags, and over the next 0.3 s or so the free-running speed
        // goes down with it
        double rpm = 325;
        for (int i = 0; i < 40; i++) {
            rpm += (250 - rpm) * 0.25;
            step(0.02, rpm, 10);
            assertFalse(intake.hasPickedUp());
        }
        assertEquals(300, intake.getRpm(), 0.1);  // as on a 12 V battery
    }

    @Test
    public void theBatteryIsNotReadEveryLoop() {
        intake.allowDeploy();
        intake.deploy();
        for (int i = 0; i < 50; i++) step(0.02, 300);  // 1 s
        verify(battery, atMost(11)).getVoltage();
    }

    @Test
    public void withNoBatteryReadingTheSpeedIsUsedAsItIs() throws Exception {
        HardwareMap map = hardwareMapWith(Collections.emptyList());
        when(map.get(DcMotorEx.class, "IntakeMotor")).thenReturn(motor);
        intake = new Intake(map, () -> now[0]);
        intake.allowDeploy();
        intake.deploy();
        step(0.35, 300);
        assertEquals(300, intake.getRpm(), 1e-6);
        for (int i = 0; i < 3; i++) step(0.02, 200);
        assertTrue(intake.hasPickedUp());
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
    public void aMissingMotorAndServosAreReportedAndNothingCrashes() throws Exception {
        Intake bare = new Intake(hardwareMapWith(Collections.emptyList()), () -> now[0]);
        assertEquals("\"IntakeMotor\", \"IntakeServoLeft\", \"IntakeServoRight\"", bare.missingDevices());
        bare.allowDeploy();
        bare.deploy();
        bare.update();
        bare.reject();
        bare.stow();
        assertFalse(bare.hasPickedUp());
    }

    @Test
    public void countsEachPickupOnceAndKeepsCountingAfterAnotherDeploy() {
        intake.allowDeploy();
        intake.deploy();
        step(0.4, 1000);
        step(0.02, 1000);
        for (int ball = 1; ball <= 2; ball++) {
            for (int i = 0; i < 10; i++) step(0.02, 700);  // one long dip
            assertEquals(ball, intake.pickupCount());
            step(0.02, 1000);
        }
        intake.deploy();
        assertFalse(intake.hasPickedUp());
        assertEquals(2, intake.pickupCount());
    }
}
