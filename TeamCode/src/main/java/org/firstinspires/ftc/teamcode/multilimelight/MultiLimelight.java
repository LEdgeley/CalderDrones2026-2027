/*
 * Multi Limelight for FTC: https://github.com/LEdgeley/ftc-multi-limelight
 * Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
 * MIT licence: see the LICENSE file in that repository.
 */
package org.firstinspires.ftc.teamcode.multilimelight;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

import java.io.IOException;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * Lets a REV Control Hub talk to more than one Limelight 3A camera at the same time.
 *
 * THE PROBLEM
 * Each Limelight 3A plugs into a USB port, but it appears to the Control Hub as a network card
 * (a "USB-Ethernet" interface, named eth0, eth1, ...). The Control Hub's Android only ever
 * switches on ONE of these interfaces, so with two cameras plugged in, only one of them works.
 *
 * WHAT THIS CLASS DOES
 * A background thread checks the network interfaces every few seconds. For every Limelight
 * interface that Android has left switched off, it:
 *   1. switches the interface on and asks the camera for an address (DHCP), and
 *   2. adds a routing rule so that the Robot Controller app can send data through it.
 * If a camera is unplugged and plugged back in (or reboots after a brown-out), the next check
 * sets it up again. You do not need to restart anything.
 *
 * HOW TO USE IT
 * You don't have to call anything: the thread starts by itself when the Robot Controller app
 * starts. In your OpMode, before you use the cameras, you can wait for them to be ready:
 *
 *     MultiLimelight.waitForCameras(2, 30000);    // wait up to 30 s for 2 cameras
 *     telemetry.addData("Limelights", MultiLimelight.getStatus());
 *
 * Then use each camera exactly as normal:
 *
 *     Limelight3A front = hardwareMap.get(Limelight3A.class, "limelightFront");
 *
 * SAFETY
 * Nothing is written to the Control Hub's storage. Every change is undone by a reboot, and
 * calling this again is always safe. See docs/how-it-works.md for the full explanation.
 *
 * LOGS
 * Everything this class does is written to the robot log under the tag "MultiLimelight".
 * To read it from a laptop:  adb logcat -d -s MultiLimelight
 */
public final class MultiLimelight {

    /** How often the background thread checks the cameras. */
    private static final int CHECK_EVERY_MS = 3000;

    /**
     * How long a switched-off interface must stay switched off before we switch it on ourselves.
     * This gives Android the first chance to pick it up, so we never fight Android over one.
     */
    private static final int GIVE_ANDROID_FIRST_CHANCE_MS = 3000;

    /** Shown in the log, so you can tell which version of this code was running. */
    private static final String VERSION = "1.0";

    // ---------------------------------------------------------------------------------------------
    // What we remember between checks. Only used while holding the class lock (synchronized).
    // ---------------------------------------------------------------------------------------------

    /** Interfaces that WE switched on. Android looks after any other interface that is on. */
    private static final Set<String> interfacesWeSetUp = new HashSet<>();

    /** For each switched-off interface: the time we first noticed it was off. */
    private static final Map<String, Long> firstSeenOff = new HashMap<>();

    /** The background thread, once started. */
    private static Thread checker;

    /** The latest status line, for telemetry. "volatile" because two threads read and write it. */
    private static volatile String status = "not started";

    /** How many cameras currently have an address (so are ready to use). */
    private static volatile int camerasReady = 0;

    /** The last error message we logged, so a repeating error is only logged once. */
    private static String lastError = "";

    private MultiLimelight() {}   // Everything here is static: you never need "new MultiLimelight()".

    // =============================================================================================
    // The parts you use from your OpMode
    // =============================================================================================

    /** A one-line summary of every Limelight interface, for telemetry. */
    public static String getStatus() {
        return status;
    }

    /** How many Limelights currently have a network address and can be used. */
    public static int getCamerasReady() {
        return camerasReady;
    }

    /**
     * Waits until at least cameraCount Limelights are ready, or until timeoutMs
     * milliseconds have passed. Call it in your OpMode's init, before you start the cameras.
     *
     * @return true if enough cameras are ready, false if we ran out of time.
     */
    public static boolean waitForCameras(int cameraCount, long timeoutMs) {
        start();   // Normally already running; this is just in case.
        long giveUpAt = System.currentTimeMillis() + timeoutMs;
        while (camerasReady < cameraCount && System.currentTimeMillis() < giveUpAt) {
            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                // The OpMode was stopped while we were waiting. Pass the stop on and give up.
                Thread.currentThread().interrupt();
                return false;
            }
        }
        return camerasReady >= cameraCount;
    }

    /**
     * Starts the background thread, if it isn't already running.
     *
     * You don't normally need to call this: the @OnCreateEventLoop annotation below
     * makes the FTC SDK call it automatically when the Robot Controller app starts (and again
     * on "Restart Robot", when it notices the thread is already running and does nothing).
     */
    @OnCreateEventLoop
    public static void onRobotControllerStart(Context context, FtcEventLoop eventLoop) {
        start();
    }

    /** Starts the background thread, if it isn't already running. */
    public static void start() {
        // A separate lock from the checks, so an OpMode calling this never waits for a slow check.
        synchronized (startLock) {
            if (checker != null && checker.isAlive()) return;

            log("starting, version " + VERSION);
            checker = new Thread(MultiLimelight::checkForever, "MultiLimelight");
            checker.setDaemon(true);                    // Don't keep the app alive for this thread.
            checker.setPriority(Thread.MIN_PRIORITY);   // Never slow down the robot's main loop.
            checker.start();
        }
    }

    private static final Object startLock = new Object();

    // =============================================================================================
    // The background thread
    // =============================================================================================

    private static void checkForever() {
        while (true) {
            try {
                checkOnce();
                clearError();
            } catch (IOException e) {
                // Usually a slow or missing reply from the Control Hub. The next check retries.
                logError("check failed, will retry: " + e.getMessage());
                status = "error: " + e.getMessage() + " (will retry)";
            } catch (RuntimeException e) {
                // A bug or something unexpected. Log it, but keep the thread alive.
                logError("check crashed, will retry: " + e);
                status = "error: " + e;
            }

            try {
                Thread.sleep(CHECK_EVERY_MS);
            } catch (InterruptedException e) {
                log("stopped");
                return;
            }
        }
    }

    /**
     * One check: switch on any Limelight interface that needs it, then make sure every
     * interface has its routing rule. Each step is safe to repeat, so if a reply ever goes
     * missing, the next check simply finishes the job.
     */
    private static synchronized void checkOnce() throws IOException {
        NetworkState network = NetworkState.read();
        logIfChanged(network);
        forgetUnpluggedInterfaces(network);

        // Step 1: switch on the interfaces that need it.
        boolean changedSomething = false;
        for (NetworkState.Interface iface : network.interfaces) {
            if (iface.isOn) {
                firstSeenOff.remove(iface.name);

                // One of ours, switched on but no address: the camera wasn't ready last time. Retry.
                if (iface.address == null && interfacesWeSetUp.contains(iface.name)) {
                    log(iface.name + " is on but has no address; asking the camera again");
                    switchOn(iface.name);
                    changedSomething = true;
                }
            } else if (shouldSwitchOn(iface, network)) {
                // Remember it as ours BEFORE switching it on, so that if the reply goes missing
                // we still treat it as ours next time.
                interfacesWeSetUp.add(iface.name);
                firstSeenOff.remove(iface.name);
                switchOn(iface.name);
                changedSomething = true;
            }
        }

        // If we changed anything, read again so we see the new addresses.
        if (changedSomething) {
            network = NetworkState.read();
        }

        // Step 2: every interface with an address needs a routing rule (see addRoutingRule).
        for (NetworkState.Interface iface : network.interfaces) {
            String subnet = iface.subnet();
            if (subnet != null && !network.subnetsWithRules.contains(subnet)) {
                addRoutingRule(subnet, iface.name);
                network.subnetsWithRules.add(subnet);
            }
        }

        camerasReady = network.countWithAddress();
        setStatus(network.describe(interfacesWeSetUp));
    }

    /**
     * Decides whether to switch on an interface that is currently off.
     *
     * We only do it when Android already has a different interface switched on (so we know
     * Android has made its choice and won't take this one), and only after this interface has
     * been off for a few seconds (to give Android the first chance, for example at power-up).
     */
    private static boolean shouldSwitchOn(NetworkState.Interface iface, NetworkState network) {
        if (!network.androidHasOneOn(interfacesWeSetUp)) {
            return false;
        }

        Long offSince = firstSeenOff.get(iface.name);
        if (offSince == null) {
            log(iface.name + " is off; giving Android " + GIVE_ANDROID_FIRST_CHANCE_MS
                    + " ms to take it first");
            firstSeenOff.put(iface.name, System.currentTimeMillis());
            return false;
        }
        return System.currentTimeMillis() - offSince >= GIVE_ANDROID_FIRST_CHANCE_MS;
    }

    /** When a camera is unplugged its interface disappears. Forget it, so a replug starts fresh. */
    private static void forgetUnpluggedInterfaces(NetworkState network) {
        Set<String> present = network.interfaceNames();
        for (String name : interfacesWeSetUp) {
            if (!present.contains(name)) {
                log(name + " disappeared (camera unplugged or restarting)");
            }
        }
        interfacesWeSetUp.retainAll(present);
        firstSeenOff.keySet().retainAll(present);
    }

    // =============================================================================================
    // The two commands that change things. Both need administrator ("root") rights, so they go
    // through AdbShell. Both are safe to run again if they have already been run.
    // =============================================================================================

    /**
     * Switches an interface on and asks the Limelight on it for an address.
     *
     *   - "ip link set eth1 up" switches the interface on.
     *   - "dhcptool eth1" asks the camera (which runs a small DHCP server) for an address,
     *     for example 172.29.1.20.
     *   - dhcptool also makes the camera the hub's "default route" (where ALL internet traffic
     *     goes). We don't want that, so "ip route del default dev eth1" removes it.
     */
    private static void switchOn(String name) throws IOException {
        log("switching on " + name);
        String output = AdbShell.runAsRoot(
                "ip link set " + name + " up; "
                        + "sleep 2; "
                        + "dhcptool " + name + " 2>&1; "
                        + "ip route del default dev " + name + " 2>/dev/null; "
                        + "true",
                25000);
        log(name + " switched on. dhcptool said: " + AdbShell.oneLine(output));
    }

    /**
     * Adds a routing rule for one camera's subnet, for example 172.29.1.0/24.
     *
     * Android only lets ordinary apps (like the Robot Controller app) use networks that
     * Android itself set up. This rule says "traffic for this subnet may use the main routing
     * table", which is where the route to the camera lives. Without it, the camera's interface
     * would be on, but the app's messages to it would never arrive.
     */
    private static void addRoutingRule(String subnet, String interfaceName) throws IOException {
        log("adding routing rule for " + subnet + " (" + interfaceName + ")");
        AdbShell.runAsRoot(
                "ip rule add to " + subnet + " lookup main prio " + NetworkState.RULE_PRIORITY,
                5000);
    }

    // =============================================================================================
    // Logging. Everything goes into the robot log (logcat) under the tag "MultiLimelight".
    // =============================================================================================

    private static final String TAG = "MultiLimelight";
    private static String lastLoggedNetwork = "";

    static void log(String message) {
        RobotLog.ii(TAG, message);
    }

    /** Records the network state in the log, but only when it changes. */
    private static void logIfChanged(NetworkState network) {
        String now = network.describe(interfacesWeSetUp) + " | rules for " + network.subnetsWithRules;
        if (!now.equals(lastLoggedNetwork)) {
            log("network: " + now);
            lastLoggedNetwork = now;
        }
    }

    private static void setStatus(String newStatus) {
        if (!newStatus.equals(status)) log("status: " + newStatus);
        status = newStatus;
    }

    /** Logs an error, but only once until it changes, so a repeating error can't flood the log. */
    private static synchronized void logError(String message) {
        if (message.equals(lastError)) return;
        lastError = message;
        RobotLog.ee(TAG, message);
    }

    private static synchronized void clearError() {
        if (!lastError.isEmpty()) log("working again after: " + lastError);
        lastError = "";
    }
}
