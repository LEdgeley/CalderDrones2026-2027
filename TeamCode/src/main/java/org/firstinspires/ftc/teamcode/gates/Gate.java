package org.firstinspires.ftc.teamcode.gates;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.helpers.Devices;

import java.util.function.DoubleSupplier;

/**
 * One feed gate. feed() opens it for Gates.feedMs to let one ball through; Gates.update() closes it
 * again. If its servo isn't in the configuration it's disabled: it never opens.
 */
public class Gate {
    private final String name;
    private final Servo servo;  // null when disabled
    // Read each time, so changes made in Panels take effect
    private final DoubleSupplier openPosition, closedPosition;
    private final ElapsedTime sinceFeed = new ElapsedTime();
    /** Remembered, so the servo is only written when the gate changes. */
    private boolean open = false;

    /** closeNow: false for a TeleOp, whose INIT mustn't move anything (Gates.forTeleOp). */
    Gate(HardwareMap hardwareMap, String name, DoubleSupplier openPosition, DoubleSupplier closedPosition, boolean closeNow) {
        this.name = name;
        this.openPosition = openPosition;
        this.closedPosition = closedPosition;
        servo = Devices.get(hardwareMap, Servo.class, name, s -> { if (closeNow) s.setPosition(closedPosition.getAsDouble()); });
    }

    /** At START: closed, if it isn't open for a feed. */
    void start() {
        if (servo != null && !open) servo.setPosition(closedPosition.getAsDouble());
    }

    /** Let one ball through. */
    public void feed() {
        if (servo == null) return;
        if (!open) {
            servo.setPosition(openPosition.getAsDouble());
            open = true;
        }
        sinceFeed.reset();
    }

    void update() {
        if (open && sinceFeed.milliseconds() > Gates.feedMs) {
            servo.setPosition(closedPosition.getAsDouble());
            open = false;
        }
    }

    public boolean isOpen() {
        return open;
    }

    /** The servo's name in quotes if it's missing, otherwise "". */
    String missingDevice() {
        return Devices.missing(servo, name);
    }

    @Override
    public String toString() {
        return name;
    }
}
