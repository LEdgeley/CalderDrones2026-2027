package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.junit.Test;

import java.util.Collections;
import java.util.List;

public class BatteryTest {
    private static final long MS = 1_000_000L;
    private final VoltageSensor sensor = mock(VoltageSensor.class);
    private final long[] now = {5};

    private static HardwareMap mapWith(List<VoltageSensor> sensors) throws Exception {
        HardwareMap map = mock(HardwareMap.class);
        @SuppressWarnings("unchecked")
        HardwareMap.DeviceMapping<VoltageSensor> mapping = mock(HardwareMap.DeviceMapping.class);
        when(mapping.iterator()).thenAnswer(i -> sensors.iterator());
        java.lang.reflect.Field field = HardwareMap.class.getField("voltageSensor");
        field.setAccessible(true);
        field.set(map, mapping);
        return map;
    }

    @Test
    public void itIsReadOnceEveryTenthOfASecondHoweverOftenItIsAskedFor() throws Exception {
        when(sensor.getVoltage()).thenReturn(13.0, 12.5);
        Battery battery = new Battery(mapWith(Collections.singletonList(sensor)), () -> now[0]);
        for (int i = 0; i < 10; i++) {
            assertEquals(13.0, battery.volts(), 0);
            now[0] += 9 * MS;
        }
        verify(sensor, times(1)).getVoltage();
        now[0] += 10 * MS;
        assertEquals(12.5, battery.volts(), 0);
        verify(sensor, times(2)).getVoltage();
    }

    @Test
    public void withNoSensorThereIsNoReading() throws Exception {
        assertTrue(Double.isNaN(new Battery(mapWith(Collections.emptyList()), () -> now[0]).volts()));
    }

    @Test
    public void everythingOnOneRobotSharesOne() throws Exception {
        HardwareMap map = mapWith(Collections.singletonList(sensor));
        assertSame(Battery.of(map), Battery.of(map));
        assertNotSame(Battery.of(map), Battery.of(mapWith(Collections.emptyList())));
    }
}
