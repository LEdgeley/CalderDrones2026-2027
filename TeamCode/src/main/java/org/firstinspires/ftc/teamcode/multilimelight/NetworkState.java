/*
 * Multi Limelight for FTC: https://github.com/LEdgeley/ftc-multi-limelight
 * Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
 * MIT licence: see the LICENSE file in that repository.
 */
package org.firstinspires.ftc.teamcode.multilimelight;

import java.io.IOException;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * A snapshot of the Control Hub's Limelight network interfaces (eth0, eth1, ...) and of the
 * routing rules that MultiLimelight has added.
 *
 * Reading it runs one quick shell command that needs no administrator rights and changes
 * nothing, so it is safe to do every few seconds.
 */
final class NetworkState {

    /**
     * The priority number used for our routing rules. Any number that Android doesn't use
     * itself would do; we also use it to find our own rules again.
     */
    static final int RULE_PRIORITY = 9000;

    /** One network interface, for example "eth1". */
    static final class Interface {
        /** Its name, for example "eth1". Android may give the same camera a different name after a reboot. */
        String name;

        /** True if the interface is switched on. */
        boolean isOn;

        /** Its address and prefix, for example "172.29.1.20/24", or null if it has none yet. */
        String address;

        /**
         * The subnet this interface is on, for example "172.29.1.0/24", or null if it has no
         * address. Each Limelight uses its own subnet: 172.29.0.x, 172.29.1.x and so on.
         */
        String subnet() {
            if (address == null || !address.endsWith("/24")) return null;
            String ip = address.substring(0, address.indexOf('/'));          // "172.29.1.20"
            return ip.substring(0, ip.lastIndexOf('.')) + ".0/24";            // "172.29.1.0/24"
        }
    }

    /** Every eth interface, on or off. */
    final List<Interface> interfaces = new ArrayList<>();

    /** The subnets that already have one of our routing rules. */
    final Set<String> subnetsWithRules = new HashSet<>();

    /**
     * True if Android has switched on one of the interfaces itself (that is, one that is on
     * but that we didn't switch on).
     */
    boolean androidHasOneOn(Set<String> interfacesWeSetUp) {
        for (Interface iface : interfaces) {
            if (iface.isOn && !interfacesWeSetUp.contains(iface.name)) return true;
        }
        return false;
    }

    int countWithAddress() {
        int count = 0;
        for (Interface iface : interfaces) {
            if (iface.address != null) count++;
        }
        return count;
    }

    Set<String> interfaceNames() {
        Set<String> names = new HashSet<>();
        for (Interface iface : interfaces) names.add(iface.name);
        return names;
    }

    /** A one-line summary, for example: "eth0 172.29.0.20/24 (Android); eth1 172.29.1.20/24 (set up by us)". */
    String describe(Set<String> interfacesWeSetUp) {
        if (interfaces.isEmpty()) return "no Limelights found";

        List<String> parts = new ArrayList<>();
        for (Interface iface : interfaces) {
            String state;
            if (iface.address != null) state = iface.address;
            else if (iface.isOn) state = "on, no address yet";
            else state = "off";

            String who = "";
            if (iface.isOn) who = interfacesWeSetUp.contains(iface.name) ? " (set up by us)" : " (Android)";

            parts.add(iface.name + " " + state + who);
        }
        return String.join("; ", parts);
    }

    // ---------------------------------------------------------------------------------------------
    // Reading the state
    // ---------------------------------------------------------------------------------------------

    /*
     * The shell command below prints something like this:
     *
     *     IF eth0 0x1003
     *         inet 172.29.0.20/24 brd 172.29.0.255 scope global eth0
     *     IF eth1 0x1002
     *     RULES
     *     9000:   from all to 172.29.0.0/24 lookup main
     *
     * "IF" lines come from /sys/class/net/<name>/flags; the lowest bit of the flags is 1 when the
     * interface is switched on. The "inet" line is the interface's address, if it has one.
     * After "RULES" come our routing rules (only the ones with our priority number).
     */
    private static final String READ_COMMAND =
            "for p in /sys/class/net/eth*; do "
                    + "[ -e \"$p\" ] || continue; "
                    + "i=${p##*/}; "
                    + "echo \"IF $i $(cat $p/flags)\"; "
                    + "ip -4 addr show $i | grep inet; "
                    + "done; "
                    + "echo RULES; "
                    + "ip rule | grep \"^" + RULE_PRIORITY + ":\"";

    private static final int SWITCHED_ON_FLAG = 0x1;
    private static final Pattern ADDRESS = Pattern.compile("inet (\\d+\\.\\d+\\.\\d+\\.\\d+/\\d+)");
    private static final Pattern RULE = Pattern.compile("to (\\d+\\.\\d+\\.\\d+\\.\\d+/\\d+) lookup main");

    /** Reads the current state from the Control Hub. */
    static NetworkState read() throws IOException {
        String output = AdbShell.run(READ_COMMAND, 5000);

        NetworkState state = new NetworkState();
        Interface current = null;
        boolean readingRules = false;

        for (String line : output.split("\n")) {
            line = line.trim();

            if (line.equals("RULES")) {
                readingRules = true;

            } else if (readingRules) {
                Matcher rule = RULE.matcher(line);
                if (rule.find()) state.subnetsWithRules.add(rule.group(1));

            } else if (line.startsWith("IF ")) {
                String[] parts = line.split("\\s+");     // "IF", "eth1", "0x1002"
                if (parts.length < 3) continue;
                current = new Interface();
                current.name = parts[1];
                current.isOn = isSwitchedOn(parts[2]);
                state.interfaces.add(current);

            } else if (current != null && current.address == null) {
                Matcher address = ADDRESS.matcher(line);
                if (address.find()) current.address = address.group(1);
            }
        }
        return state;
    }

    private static boolean isSwitchedOn(String flags) {
        try {
            return (Integer.decode(flags) & SWITCHED_ON_FLAG) != 0;
        } catch (NumberFormatException e) {
            return false;
        }
    }
}
