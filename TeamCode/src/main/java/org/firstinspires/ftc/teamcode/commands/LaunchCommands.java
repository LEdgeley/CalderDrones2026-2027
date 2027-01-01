package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;

import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Launching. A launch waits until it can shoot well and then feeds once: no auto-collect is running
 * (one that is has the camera down), the camera is up with a distance (ShotReadiness), the aim is
 * locked if auto-aim is on (so a shot never leaves while the robot is still turning; with auto-aim
 * off the gunner is aiming by hand and nothing is checked), the CELL is confirmed up (HiveTracker),
 * and the flywheel is at that distance's RPM. A single launch is dropped if the camera sees that the
 * CELL is down or tipping, or if it can't be confirmed up for maxUnsureSeconds. Fire All just pauses.
 * Asking a launch for more balls (addBall()) feeds them one after another, as each is ready.
 * The OpMode sets the flywheels' RPM every loop. Each launch claims its launcher's Gate, so a
 * launcher only has one launch at a time.
 */
@Configurable
public final class LaunchCommands {
    /** Fire everything: after a feed, each launcher waits this long before its next (for the gate and the next ball). */
    public static double fireAllIntervalMs = 300;
    /**
     * A queued launch with the aim ready is dropped after this long (seconds) without the CELL being
     * confirmed up, so that it can't go off much later when nobody expects it.
     */
    public static double maxUnsureSeconds = 3.0;
    /** The most balls one launcher can have waiting. The robot holds four. */
    public static int maxWaiting = 4;
    /**
     * A launch's gate isn't opened again until this long after it last opened: Gates.feedMs, then time for the
     * servo to close far enough to hold the next ball back (in the sim, one that hasn't lets nothing through).
     */
    public static double feedIntervalMs = 350;

    private LaunchCommands() {
    }

    /** What every launch waits for apart from its flywheel. */
    public static class Conditions {
        final LimelightCamera camera;
        final ShotReadiness readiness;
        final BooleanSupplier collecting;
        final BooleanSupplier aimReady;
        final Supplier<HiveTracker.Status> cell;

        /**
         * aimReady says whether the aim allows a shot: true when auto-aim is off (the gunner is
         * aiming by hand) or locked, false while it is still turning. cell says whether the CELL
         * a shot would go at is up.
         */
        public Conditions(LimelightCamera camera, ShotReadiness readiness, BooleanSupplier collecting,
                          BooleanSupplier aimReady, Supplier<HiveTracker.Status> cell) {
            this.camera = camera;
            this.readiness = readiness;
            this.collecting = collecting;
            this.aimReady = aimReady;
            this.cell = cell;
        }

        /** Ask for the camera up (unless a collect has it down) and say whether a shot can go. */
        boolean ready() {
            if (collecting.getAsBoolean()) return false;
            if (!aimReady.getAsBoolean()) return false;
            camera.setMode(LimelightCamera.Mode.TAGS);
            return cell.get() == HiveTracker.Status.UP && readiness.isReady();
        }

        /** Whether the camera can see that the CELL is down, or that the HIVE is tipping. */
        boolean cellDown() {
            return cell.get() == HiveTracker.Status.DOWN;
        }

        /** Whether a shot could be aimed now, but the CELL isn't confirmed up. */
        boolean cellUnsure() {
            return !collecting.getAsBoolean() && aimReady.getAsBoolean() && cell.get() == HiveTracker.Status.UNSURE;
        }
    }

    /** One or more shots from one launcher, queued until each can go. */
    public static class Launch implements Command {
        private final BallLauncher launcher;
        private final Conditions conditions;
        private final Consumer<EndCondition> onEnd;
        private final Consumer<String> onDropped;
        /** Balls asked for and not fed yet. */
        private int waiting;
        private boolean dropped;
        /** When it last fed a ball (System.nanoTime()), kept from one launch to the next. */
        private long lastFeedNanos;
        private boolean everFed = false;
        /** Since when it has only been unsure of the CELL (System.nanoTime()), while unsure is true. */
        private long unsureSinceNanos;
        private boolean unsure;

        /** onDropped is told why, if the launch is given up because of the HIVE. */
        public Launch(BallLauncher launcher, Conditions conditions, Consumer<EndCondition> onEnd,
                      Consumer<String> onDropped) {
            this.launcher = launcher;
            this.conditions = conditions;
            this.onEnd = onEnd;
            this.onDropped = onDropped;
        }

        /** While it's scheduled: feed one more ball after those already waiting. False if maxWaiting are. */
        public boolean addBall() {
            if (waiting >= maxWaiting) return false;
            waiting++;
            return true;
        }

        /** How many balls it has still to feed. */
        public int waiting() {
            return isScheduled() ? waiting : 0;
        }

        /** Scheduled, with a ball not fed yet. */
        public boolean isWaiting() {
            return waiting() > 0;
        }

        /** Waiting, with the aim ready, for the camera to confirm that the CELL is up. */
        public boolean isWaitingForCell() {
            return isWaiting() && unsure;
        }

        @Override
        public Set<Object> requirements() {
            return Set.of(launcher.gate);
        }

        @Override
        public int priority() {
            return Requirements.ASSIST;
        }

        @Override
        public InterruptedBehavior interruptedBehavior() {
            return InterruptedBehavior.END;
        }

        @Override
        public ConflictBehavior conflictBehavior() {
            return ConflictBehavior.OVERRIDE;
        }

        @Override
        public BlockedBehavior blockedBehavior() {
            return BlockedBehavior.QUEUE;
        }

        @Override
        public void start() {
            waiting = 1;
            dropped = false;
            unsure = false;
        }

        @Override
        public boolean done() {
            return dropped || (waiting == 0 && !launcher.gate.isOpen());
        }

        @Override
        public void execute() {
            execute(System.nanoTime());
        }

        /** As execute(), with the time given, so tests can control it. */
        void execute(long nowNanos) {
            if (waiting == 0 || dropped) return;
            if (conditions.cellDown()) {
                drop("the CELL is down or tipping");
                return;
            }
            if (!conditions.cellUnsure()) {
                unsure = false;
            } else if (!unsure) {
                unsure = true;
                unsureSinceNanos = nowNanos;
            } else if ((nowNanos - unsureSinceNanos) / 1e9 > maxUnsureSeconds) {
                drop("the camera can't see that the CELL is up");
                return;
            }
            boolean spaced = !everFed || nowNanos - lastFeedNanos >= (long) (feedIntervalMs * 1e6);
            if (conditions.ready() && spaced && !launcher.gate.isOpen() && launcher.isReady()) {
                launcher.fire();
                waiting--;
                everFed = true;
                lastFeedNanos = nowNanos;
            }
        }

        private void drop(String why) {
            dropped = true;
            onDropped.accept(why);
        }

        @Override
        public void end(EndCondition endCondition) {
            onEnd.accept(endCondition);
        }
    }

    /** Fire everything: feeds each launcher whenever it's ready, until held() goes false. Pauses while the CELL isn't up. */
    public static class FireAll implements Command {
        private final BallLauncher[] launchers;
        private final Conditions conditions;
        private final BooleanSupplier held;
        /** Each launcher's last feed (System.nanoTime()), or 0 if it hasn't fed in this hold. */
        private final long[] lastFeedNanos;
        private final Set<Object> gates = new HashSet<>();
        private int feeds;

        public FireAll(Conditions conditions, BooleanSupplier held, BallLauncher... launchers) {
            this.launchers = launchers;
            this.conditions = conditions;
            this.held = held;
            lastFeedNanos = new long[launchers.length];
            for (BallLauncher launcher : launchers) gates.add(launcher.gate);
        }

        public int feeds() {
            return feeds;
        }

        @Override
        public Set<Object> requirements() {
            return gates;
        }

        @Override
        public int priority() {
            return Requirements.ASSIST;
        }

        @Override
        public InterruptedBehavior interruptedBehavior() {
            return InterruptedBehavior.END;
        }

        @Override
        public ConflictBehavior conflictBehavior() {
            return ConflictBehavior.OVERRIDE;  // takes over from a queued single launch
        }

        @Override
        public BlockedBehavior blockedBehavior() {
            return BlockedBehavior.CANCEL;
        }

        @Override
        public void start() {
            feeds = 0;
            Arrays.fill(lastFeedNanos, 0L);
        }

        @Override
        public boolean done() {
            return !held.getAsBoolean();
        }

        @Override
        public void execute() {
            if (!conditions.ready()) return;
            long now = System.nanoTime();
            for (int i = 0; i < launchers.length; i++) {
                BallLauncher l = launchers[i];
                boolean spaced = lastFeedNanos[i] == 0 || now - lastFeedNanos[i] >= (long) (fireAllIntervalMs * 1e6);
                if (spaced && !l.gate.isOpen() && l.isReady()) {
                    l.fire();
                    lastFeedNanos[i] = now;
                    feeds++;
                }
            }
        }

        @Override
        public void end(EndCondition endCondition) {
        }
    }
}
