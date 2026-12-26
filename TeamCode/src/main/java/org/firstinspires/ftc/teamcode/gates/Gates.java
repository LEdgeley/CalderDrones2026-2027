package org.firstinspires.ftc.teamcode.gates;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.helpers.Devices;
import org.firstinspires.ftc.teamcode.helpers.HardwareNames;

/**
 * The Pollen and Nectar feed gates and their settings. pollen.feed() / nectar.feed() open a gate for
 * feedMs to let one ball through; call update() every loop to close them again.
 */
@Configurable
public class Gates {
    // Each gate has its own positions, as mirrored servos usually need different values
    public static double pollenOpenPosition = 1.0;
    public static double pollenClosedPosition = 0.0;
    public static double nectarOpenPosition = 1.0;
    public static double nectarClosedPosition = 0.0;
    /** How long a gate stays open per ball. */
    public static long feedMs = 250;

    public final Gate pollen, nectar;

    /** For an auto: closes both gates now, in INIT. */
    public Gates(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** For a TeleOp: the gates don't move until start(), as nothing may between AUTO and TELEOP (rule G403). */
    public static Gates forTeleOp(HardwareMap hardwareMap) {
        return new Gates(hardwareMap, false);
    }

    private Gates(HardwareMap hardwareMap, boolean closeNow) {
        pollen = new Gate(hardwareMap, HardwareNames.POLLEN_GATE, () -> pollenOpenPosition, () -> pollenClosedPosition, closeNow);
        nectar = new Gate(hardwareMap, HardwareNames.NECTAR_GATE, () -> nectarOpenPosition, () -> nectarClosedPosition, closeNow);
    }

    /** Call at START: closes both gates. */
    public void start() {
        pollen.start();
        nectar.start();
    }

    /** Names of missing gate servos in quotes, or "" if both were found. */
    public String missingDevices() {
        return Devices.join(pollen.missingDevice(), nectar.missingDevice());
    }

    /** Call every loop: closes each gate again after feedMs. */
    public void update() {
        pollen.update();
        nectar.update();
    }
}
