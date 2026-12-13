package org.firstinspires.ftc.teamcode.helpers;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/*
 * OFF-SEASON EXPERIMENT. Game Q&A QA65: "does not appear to violate R706"; final say with each event's LRI.
 *
 * Brings up the USB-Ethernet interfaces of extra Limelight 3As, which the stock Control Hub
 * OS leaves switched off because Android 7's Ethernet service only manages one interface.
 *
 * Android does not always pick the same interface, so nothing here assumes a name. For every
 * eth interface that Android has left switched off (administratively down), it runs:
 *   ip link set ethN up ; dhcptool ethN
 *   ip route del default dev ethN          (dhcptool adds an unwanted default route)
 * and for every eth interface with an address, makes sure there is a routing rule
 *   ip rule add to <its /24 subnet> lookup main prio 9000   (so non-root apps can reach it)
 *
 * The rule step covers every camera on every pass, so a command whose reply goes missing
 * (seen on hardware: the command runs but the adb reply never arrives) is fixed on the next pass.
 *
 * A background watcher, started at app start, checks every few seconds and recovers a camera
 * that disconnects and reconnects, with no OpMode restart needed. Each check is one quick,
 * non-root shell command; setup commands only run when something needs fixing.
 *
 * How: connects to the Control Hub's own adb daemon on 127.0.0.1:5555 (listening, no key
 * auth: ro.adb.secure=0), opens a shell, and uses the built-in su (allowed for the shell
 * user on this userdebug build) for the commands that need root.
 *
 * Handles any number of Limelights (one per eth interface); in practice the limit is hub ports
 * and 5 V power. Each Limelight needs its own USB index so it uses its own subnet.
 *
 * Nothing is written to the OS; a reboot undoes it. Safe to call repeatedly.
 * Formerly Eth1Bringup: delete that file when adding this one, or two watchers will run.
 *
 * Logs everything under the logcat tag "MultiLimelightNetwork":  adb logcat -d -s MultiLimelightNetwork
 * (the lines also appear in the FIRST match logs on the Control Hub).
 */
public final class MultiLimelightNetwork {

    private static final String TAG = "MultiLimelightNetwork";
    private static final String HOST = "127.0.0.1";
    private static final int PORT = 5555;

    /** ensure(): how long to wait for a second eth interface, and for Android to claim one. */
    private static final int WAIT_MS = 30000;
    private static final int WAIT_POLL_MS = 2000;

    /** Watcher: how often to check, and how long a reappeared interface stays down before we act. */
    private static final int WATCH_INTERVAL_MS = 3000;
    private static final int GRACE_MS = 3000;

    /** adb read timeouts. */
    private static final int SNAPSHOT_TIMEOUT_MS = 5000;
    private static final int SETUP_TIMEOUT_MS = 25000;
    private static final int RULE_TIMEOUT_MS = 5000;

    private static final int RULE_PRIO = 9000;
    private static final int IFF_UP = 0x1;

    /** adb calls slower than this are logged even when they succeed. */
    private static final int SLOW_CALL_MS = 2000;

    /** Bump when the logic changes, so logs show which version was running. */
    private static final String VERSION = "v3 (watcher, lost-reply recovery, logging)";

    private static volatile String status = "not run";
    private static Thread watcher;

    /** Last snapshot description and last error, so the log only records changes. Guarded by the class lock. */
    private static String lastState = "";
    private static String lastError = "";

    /** Interfaces this class has switched on (Android manages the others). Guarded by the class lock. */
    private static final Set<String> ours = new HashSet<>();
    /** When each switched-off interface was first seen down. Guarded by the class lock. */
    private static final Map<String, Long> downSince = new HashMap<>();

    private MultiLimelightNetwork() {}

    /** Latest result, for telemetry. */
    public static String getStatus() { return status; }

    /** Runs automatically when the Robot Controller's event loop starts (app start and Restart Robot). */
    @OnCreateEventLoop
    public static void onCreateEventLoop(Context context, FtcEventLoop eventLoop) {
        startWatcher();
    }

    /** Starts the background watcher if it isn't already running. */
    public static synchronized void startWatcher() {
        if (watcher != null && watcher.isAlive()) {
            log("event loop restarted; watcher already running");
            return;
        }
        log("starting watcher, " + VERSION);
        watcher = new Thread(MultiLimelightNetwork::watchLoop, "MultiLimelightNetwork");
        watcher.setDaemon(true);
        watcher.setPriority(Thread.MIN_PRIORITY);
        watcher.start();
    }

    private static void watchLoop() {
        try {
            ensure();
            while (!Thread.currentThread().isInterrupted()) {
                Thread.sleep(WATCH_INTERVAL_MS);
                try {
                    fixOnce(GRACE_MS);
                    clearError();
                } catch (IOException e) {
                    error("watcher pass failed, will retry: " + e.getMessage());
                    status = "watcher: " + e.getMessage() + " (will retry)";
                } catch (RuntimeException e) {
                    error("watcher pass crashed, will retry: " + e);
                    status = "watcher error: " + e;
                }
            }
        } catch (InterruptedException e) {
            log("watcher stopped");
        }
    }

    /**
     * Waits (up to about 30 s) for at least two eth interfaces and for Android to have switched
     * one on, then sets up the rest. Safe to call from an OpMode's init. Returns a status line.
     */
    public static synchronized String ensure() {
        log("ensure() called from thread " + Thread.currentThread().getName());
        try {
            long deadline = System.currentTimeMillis() + WAIT_MS;
            Snapshot s = null;
            while (System.currentTimeMillis() < deadline) {
                try {
                    s = snapshot();
                    clearError();
                    if (s.ifaces.size() >= 2 && s.androidHasOne()) break;
                    set("waiting: " + s.describe());
                } catch (IOException e) {
                    error("ensure() couldn't read interfaces, retrying: " + e.getMessage());
                    status = "waiting: " + e.getMessage();
                }
                Thread.sleep(WAIT_POLL_MS);
            }
            if (s == null) return set("failed: couldn't read interfaces from adb");
            if (s.ifaces.size() < 2) {
                return set("only " + s.ifaces.size() + " eth interface(s); nothing to do. " + s.describe());
            }
            if (!s.androidHasOne()) {
                return set("Android hasn't switched on any eth interface yet; not touching them. " + s.describe());
            }
            return fixOnce(0);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return set("interrupted");
        } catch (IOException e) {
            error("ensure() failed: " + e.getMessage());
            return set("failed: " + e.getMessage());
        }
    }

    /**
     * One pass: switch on any interface Android left off (after it has been down for graceMs),
     * retry DHCP on any of ours with no address, and make sure every subnet has its routing rule.
     */
    private static synchronized String fixOnce(long graceMs) throws IOException {
        Snapshot s = snapshot();
        long now = System.currentTimeMillis();
        boolean changed = false;

        // Log any change in what the interfaces look like (camera unplugged, replugged, Android took one...).
        String state = s.describe() + " | rules " + s.ruleSubnets;
        if (!state.equals(lastState)) {
            log("state: " + state);
            lastState = state;
        }

        // Forget interfaces that have disappeared (camera unplugged): a reconnect gets a fresh start.
        Set<String> present = new HashSet<>();
        for (Iface i : s.ifaces) present.add(i.name);
        for (String gone : new ArrayList<>(ours)) {
            if (!present.contains(gone)) log(gone + " disappeared (camera unplugged or rebooting)");
        }
        ours.retainAll(present);
        downSince.keySet().retainAll(present);

        for (Iface i : s.ifaces) {
            if (i.up) {
                downSince.remove(i.name);
                if (i.ipv4 == null && ours.contains(i.name)) {
                    log(i.name + " is ours and up but has no address; retrying DHCP");
                    setUp(i.name);
                    changed = true;
                }
                continue;
            }
            // Down. Leave it to Android unless Android is already busy with another interface.
            if (!s.androidHasOne()) continue;
            Long since = downSince.get(i.name);
            if (since == null) {
                downSince.put(i.name, now);
                since = now;
                if (graceMs > 0) log(i.name + " is down; giving Android " + graceMs + " ms to claim it");
            }
            if (now - since < graceMs) continue;   // give Android a moment to claim it first
            ours.add(i.name);       // before setUp: if its reply goes missing, it's still ours next pass
            downSince.remove(i.name);
            setUp(i.name);
            changed = true;
        }

        if (changed) s = snapshot();
        for (Iface i : s.ifaces) {
            String subnet = i.subnet24();
            if (subnet != null && !s.ruleSubnets.contains(subnet)) {
                log("adding routing rule for " + subnet + " (" + i.name + ")");
                runShell("add rule " + subnet, true,
                        "ip rule add to " + subnet + " lookup main prio " + RULE_PRIO, RULE_TIMEOUT_MS);
                s.ruleSubnets.add(subnet);
                changed = true;
            }
            if (i.ipv4 != null && !i.ipv4.endsWith("/24")) {
                warn(i.name + " has unexpected prefix " + i.ipv4 + "; no rule added");
            }
        }

        String line = s.describe();
        if (changed || !line.equals(status)) set(line);
        return line;
    }

    /** Switches an interface on and gets an address by DHCP. Safe to repeat. */
    private static void setUp(String name) throws IOException {
        log("setting up " + name + " (link up, DHCP, drop default route)");
        long start = System.currentTimeMillis();
        String out = runShell("set up " + name, true,
                "ip link set " + name + " up; sleep 2; dhcptool " + name + " 2>&1; "
              + "echo dhcptool_exit=$?; "
              + "ip route del default dev " + name + " 2>/dev/null; true",
                SETUP_TIMEOUT_MS);
        log(name + " setup finished in " + (System.currentTimeMillis() - start) + " ms; output: "
                + oneLine(out));
    }

    //----------------------------------------------------------------------------------------------
    // Reading the current state (one non-root shell command)
    //----------------------------------------------------------------------------------------------

    private static final class Iface {
        String name;
        boolean up;
        String ipv4;   // e.g. "172.29.0.21/24", or null

        String subnet24() {
            if (ipv4 == null || !ipv4.endsWith("/24")) return null;
            String ip = ipv4.substring(0, ipv4.indexOf('/'));
            return ip.substring(0, ip.lastIndexOf('.')) + ".0/24";
        }
    }

    private static final class Snapshot {
        final List<Iface> ifaces = new ArrayList<>();
        final Set<String> ruleSubnets = new HashSet<>();

        /** True if some eth interface is up and wasn't switched on by us (so Android has one). */
        boolean androidHasOne() {
            for (Iface i : ifaces) if (i.up && !ours.contains(i.name)) return true;
            return false;
        }

        String describe() {
            if (ifaces.isEmpty()) return "no eth interfaces";
            List<String> parts = new ArrayList<>();
            for (Iface i : ifaces) {
                String who = !i.up ? "" : (ours.contains(i.name) ? " (set up here)" : " (Android)");
                parts.add(i.name + " " + (i.ipv4 != null ? i.ipv4 : (i.up ? "up, no address" : "down")) + who);
            }
            return String.join("; ", parts);
        }
    }

    private static final Pattern INET = Pattern.compile("inet (\\d+\\.\\d+\\.\\d+\\.\\d+/\\d+)");
    private static final Pattern RULE = Pattern.compile("to (\\d+\\.\\d+\\.\\d+\\.\\d+/\\d+) lookup main");

    private static Snapshot snapshot() throws IOException {
        String out = runShell("read interfaces", false,
                "for p in /sys/class/net/eth*; do "
              + "[ -e \"$p\" ] || continue; "
              + "i=${p##*/}; "
              + "echo \"IF $i $(cat $p/flags)\"; "
              + "ip -4 addr show $i | grep inet; "
              + "done; "
              + "echo RULES; "
              + "ip rule | grep \"^" + RULE_PRIO + ":\"",
                SNAPSHOT_TIMEOUT_MS);
        Snapshot s = new Snapshot();
        Iface current = null;
        boolean inRules = false;
        for (String line : out.split("\n")) {
            line = line.trim();
            if (line.equals("RULES")) {
                inRules = true;
            } else if (inRules) {
                Matcher m = RULE.matcher(line);
                if (m.find()) s.ruleSubnets.add(m.group(1));
            } else if (line.startsWith("IF ")) {
                String[] parts = line.split("\\s+");
                if (parts.length < 3) continue;
                current = new Iface();
                current.name = parts[1];
                try {
                    current.up = (Integer.decode(parts[2]) & IFF_UP) != 0;
                } catch (NumberFormatException e) {
                    current.up = false;
                }
                s.ifaces.add(current);
            } else if (current != null) {
                Matcher m = INET.matcher(line);
                if (m.find() && current.ipv4 == null) current.ipv4 = m.group(1);
            }
        }
        return s;
    }

    //----------------------------------------------------------------------------------------------
    // Logging. Everything goes to logcat under the tag "MultiLimelightNetwork" (and into the FIRST match logs).
    // To read it:  adb logcat -d -s MultiLimelightNetwork
    //----------------------------------------------------------------------------------------------

    /** Sets the telemetry status, logging it if it changed. */
    private static String set(String s) {
        if (!s.equals(status)) log("status: " + s);
        status = s;
        return s;
    }

    private static void log(String s) { RobotLog.ii(TAG, s); }

    private static void warn(String s) { RobotLog.ww(TAG, s); }

    /** Logs an error, but only once until it changes or clears, so a stuck adb doesn't flood the log. */
    private static synchronized void error(String s) {
        if (s.equals(lastError)) return;
        lastError = s;
        RobotLog.ee(TAG, s);
    }

    private static synchronized void clearError() {
        if (!lastError.isEmpty()) log("recovered after: " + lastError);
        lastError = "";
    }

    private static String oneLine(String s) {
        String t = s.trim().replace("\r", "").replace("\n", " | ");
        return t.length() > 300 ? t.substring(0, 300) + "..." : t;
    }

    /** Runs a command through the local adb daemon, as root (via su) if asked. Labels failures by step. */
    private static String runShell(String step, boolean root, String script, int timeoutMs) throws IOException {
        // The script must not contain single quotes.
        String command = root ? "su 0 sh -c '" + script + "'" : script;
        long start = System.currentTimeMillis();
        try {
            String out = adbShell(command, timeoutMs);
            long ms = System.currentTimeMillis() - start;
            if (ms > SLOW_CALL_MS) log("slow adb call: " + step + " took " + ms + " ms");
            return out;
        } catch (IOException e) {
            long ms = System.currentTimeMillis() - start;
            String where = lastAdbStage;
            warn("adb call failed: " + step + " after " + ms + " ms, at stage '" + where + "': " + e);
            throw new IOException(step + ": " + e.getClass().getSimpleName() + " after " + ms
                    + " ms at " + where, e);
        }
    }

    /** Which part of the adb exchange we reached last; tells us where a timeout happened. */
    private static volatile String lastAdbStage = "";

    //----------------------------------------------------------------------------------------------
    // Minimal adb client (unauthenticated TCP, protocol version 1)
    //----------------------------------------------------------------------------------------------

    private static final int A_CNXN = 0x4e584e43;
    private static final int A_OPEN = 0x4e45504f;
    private static final int A_OKAY = 0x59414b4f;
    private static final int A_CLSE = 0x45534c43;
    private static final int A_WRTE = 0x45545257;
    private static final int A_AUTH = 0x48545541;

    private static final class Msg {
        int cmd, arg0, arg1;
        byte[] data;
    }

    private static String adbShell(String command, int timeoutMs) throws IOException {
        lastAdbStage = "connecting";
        try (Socket socket = new Socket()) {
            socket.connect(new InetSocketAddress(HOST, PORT), 2000);
            socket.setSoTimeout(timeoutMs);
            DataInputStream in = new DataInputStream(socket.getInputStream());
            OutputStream out = socket.getOutputStream();

            lastAdbStage = "waiting for CNXN reply";
            send(out, A_CNXN, 0x01000000, 4096, "host::\0".getBytes(StandardCharsets.US_ASCII));
            Msg hello = read(in);
            if (hello.cmd == A_AUTH) throw new IOException("adb asked for key authorisation");
            if (hello.cmd != A_CNXN) throw new IOException("unexpected adb reply 0x" + Integer.toHexString(hello.cmd));

            final int localId = 1;
            lastAdbStage = "waiting for OPEN to be accepted";
            send(out, A_OPEN, localId, 0, ("shell:" + command + "\0").getBytes(StandardCharsets.UTF_8));

            StringBuilder output = new StringBuilder();
            int writes = 0;
            while (true) {
                Msg msg = read(in);
                if (msg.cmd == A_WRTE) {
                    writes++;
                    lastAdbStage = "reading output (" + writes + " chunk(s) so far, waiting for close)";
                    output.append(new String(msg.data, StandardCharsets.UTF_8));
                    send(out, A_OKAY, localId, msg.arg0, new byte[0]);
                } else if (msg.cmd == A_CLSE) {
                    lastAdbStage = "closed";
                    send(out, A_CLSE, localId, msg.arg0, new byte[0]);
                    return output.toString();
                } else if (msg.cmd == A_OKAY) {
                    if (writes == 0) lastAdbStage = "OPEN accepted, waiting for output";
                } else {
                    lastAdbStage = "unexpected message 0x" + Integer.toHexString(msg.cmd);
                }
            }
        }
    }

    private static void send(OutputStream out, int cmd, int arg0, int arg1, byte[] data) throws IOException {
        int checksum = 0;
        for (byte b : data) checksum += b & 0xff;
        ByteBuffer header = ByteBuffer.allocate(24).order(ByteOrder.LITTLE_ENDIAN);
        header.putInt(cmd).putInt(arg0).putInt(arg1).putInt(data.length).putInt(checksum).putInt(~cmd);
        out.write(header.array());
        out.write(data);
        out.flush();
    }

    private static Msg read(DataInputStream in) throws IOException {
        byte[] raw = new byte[24];
        in.readFully(raw);
        ByteBuffer header = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN);
        Msg msg = new Msg();
        msg.cmd = header.getInt();
        msg.arg0 = header.getInt();
        msg.arg1 = header.getInt();
        int length = header.getInt();
        header.getInt(); // checksum
        int magic = header.getInt();
        if (magic != ~msg.cmd) throw new IOException("bad adb message header");
        msg.data = new byte[length];
        in.readFully(msg.data);
        return msg;
    }
}
