package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockStatic;
import static org.mockito.Mockito.when;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.mockito.MockedStatic;

import java.lang.reflect.Field;
import java.util.Collections;

/** An auto hands its pose and alliance to TeleOp only if it was started. */
public class AutoHandoverSaveTest {
    private static final Pose END = new Pose(50, 60, 1);

    private final boolean testAutoDraws = TestAuto.drawOnField;
    private final boolean loopingAutoDraws = LoopingAuto.drawOnField;
    private final boolean improvedAutoDraws = ImprovedAuto.drawOnField;

    @Before
    public void setUp() {
        MatchState.clear();
        TestAuto.drawOnField = false;
        LoopingAuto.drawOnField = false;
        ImprovedAuto.drawOnField = false;
    }

    @After
    public void tearDown() {
        Thread.interrupted();  // the SDK stops an OpMode by interrupting its thread, which here is JUnit's
        MatchState.clear();
        Scheduler.reset();
        TestAuto.drawOnField = testAutoDraws;
        LoopingAuto.drawOnField = loopingAutoDraws;
        ImprovedAuto.drawOnField = improvedAutoDraws;
    }

    @Test
    public void testAutoCancelledInInitSavesNothing() throws Exception {
        run(new TestAuto(), false);
        assertNull(MatchState.pose());
        assertNull(MatchState.alliance());
    }

    @Test
    public void loopingAutoCancelledInInitSavesNothing() throws Exception {
        run(new Blue1LoopingAuto(), false);
        assertNull(MatchState.pose());
        assertNull(MatchState.alliance());
    }

    @Test
    public void testAutoSavesOnceStarted() throws Exception {
        run(new TestAuto(), true);
        assertEquals(END, MatchState.pose());
        assertEquals(TestAuto.alliance, MatchState.alliance());
    }

    @Test
    public void loopingAutoSavesOnceStarted() throws Exception {
        run(new Blue1LoopingAuto(), true);
        assertEquals(END, MatchState.pose());
        assertEquals(Alliance.BLUE, MatchState.alliance());
    }

    @Test
    public void improvedAutoCancelledInInitSavesNothing() throws Exception {
        run(new ImprovedAuto(), false);
        assertNull(MatchState.pose());
        assertNull(MatchState.alliance());
    }

    @Test
    public void improvedAutoSavesOnceStarted() throws Exception {
        run(new ImprovedAuto(), true);
        assertEquals(END, MatchState.pose());
        assertEquals(Alliance.RED, MatchState.alliance());
    }

    /** Runs the auto with no hardware, stopping it in INIT or (if started) in its first loop. */
    private static void run(LinearOpMode auto, boolean started) throws Exception {
        auto.hardwareMap = emptyHardwareMap();
        auto.telemetry = mock(Telemetry.class);
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(END);
        when(follower.twist()).thenReturn(new Twist(0, 0, 0));
        int[] updates = {0};
        doAnswer(call -> {
            // The first update is INIT's, the second the main loop's
            if (++updates[0] == (started ? 2 : 1)) Thread.currentThread().interrupt();
            return null;
        }).when(follower).update();
        if (started) {
            Field isStarted = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal")
                    .getDeclaredField("isStarted");
            isStarted.setAccessible(true);
            isStarted.set(auto, true);
        }
        try (MockedStatic<Constants> constants = mockStatic(Constants.class)) {
            constants.when(() -> Constants.create(any())).thenReturn(follower);
            auto.runOpMode();
        }
    }

    private static HardwareMap emptyHardwareMap() throws Exception {
        HardwareMap map = mock(HardwareMap.class);
        @SuppressWarnings("unchecked")
        HardwareMap.DeviceMapping<VoltageSensor> sensors = mock(HardwareMap.DeviceMapping.class);
        when(sensors.iterator()).thenAnswer(call -> Collections.emptyIterator());
        Field field = HardwareMap.class.getField("voltageSensor");
        field.setAccessible(true);
        field.set(map, sensors);
        return map;
    }
}
