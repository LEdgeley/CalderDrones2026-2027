package org.firstinspires.ftc.teamcode.launch;

import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gate;

/** One launcher: its flywheel, the RPM it needs at each distance, and the gate that feeds it. */
public class BallLauncher {
    public final Flywheel flywheel;
    public final RpmTable rpmTable;
    public final Gate gate;

    public BallLauncher(Flywheel flywheel, RpmTable rpmTable, Gate gate) {
        this.flywheel = flywheel;
        this.rpmTable = rpmTable;
        this.gate = gate;
    }

    /** Whether the flywheel is at speed. */
    public boolean isReady() {
        return flywheel.isReady();
    }

    /** Feed one ball in. */
    public void fire() {
        gate.feed();
        flywheel.shotFired();
    }

    public boolean hasFault() {
        return flywheel.getHealth() != Flywheel.Health.OK;
    }
}
