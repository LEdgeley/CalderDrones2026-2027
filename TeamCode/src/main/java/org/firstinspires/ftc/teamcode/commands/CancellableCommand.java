package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import java.util.Collections;
import java.util.Set;

/**
 * A command that is safe to cancel while it's waiting (queued, or suspended by another command).
 *
 * Ivy 1.1.1's Scheduler.cancel() frees everything the cancelled command requires, even if it is only
 * waiting and a running command holds those parts. Cancelling an auto-aim queued behind an auto-collect
 * would let the heading lock start while the collect is still driving. So while a waiting command is
 * being cancelled, it says it requires nothing. Use this for any command that can wait and be cancelled.
 */
public abstract class CancellableCommand implements Command {
    private final Set<Object> required;
    private boolean cancelledWhileWaiting = false;

    protected CancellableCommand(Object... required) {
        this.required = Set.of(required);
    }

    @Override
    public final Set<Object> requirements() {
        return cancelledWhileWaiting ? Collections.emptySet() : required;
    }

    @Override
    public final void cancel() {
        cancelledWhileWaiting = !Scheduler.isRunning(this);
        try {
            Scheduler.cancel(this);
        } finally {
            cancelledWhileWaiting = false;
        }
    }

    /** For end(): whether it is being cancelled while waiting, so another command may be using its parts. */
    protected final boolean isCancelledWhileWaiting() {
        return cancelledWhileWaiting;
    }
}
