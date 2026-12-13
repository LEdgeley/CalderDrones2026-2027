/*
 * Multi Limelight for FTC: https://github.com/LEdgeley/ftc-multi-limelight
 * Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
 * MIT licence: see the LICENSE file in that repository.
 */
package org.firstinspires.ftc.teamcode.multilimelight;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;

/**
 * Runs a shell command on the Control Hub, from inside the Robot Controller app.
 *
 * WHY THIS IS NEEDED
 * The Robot Controller app is an ordinary Android app, so it isn't allowed to change network
 * settings. But the Control Hub runs an "adb" service (Android Debug Bridge) on port 5555: it is
 * what Android Studio connects to when you deploy code over Wi-Fi. That service gives a shell
 * on the hub, and on the Control Hub that shell may use the "su" command to run
 * commands as the administrator ("root").
 *
 * So this class connects to the hub's OWN adb service (address 127.0.0.1, which always means
 * "this device"), asks it to run a command, and returns what the command printed.
 *
 * DO I NEED TO UNDERSTAND THIS FILE?
 * No. It speaks the adb protocol, which is a few simple messages sent over a network socket.
 * You can treat it as a black box: AdbShell.run("echo hello", 5000) returns "hello".
 * The protocol is described in Android's source code, in the file protocol.txt:
 * https://android.googlesource.com/platform/packages/modules/adb/+/refs/heads/main/protocol.txt
 */
final class AdbShell {

    private static final String HOST = "127.0.0.1";   // this device
    private static final int PORT = 5555;               // the Control Hub's adb service

    private AdbShell() {}

    /** Runs a command as the normal "shell" user and returns everything it printed. */
    static String run(String command, int timeoutMs) throws IOException {
        return send(command, timeoutMs);
    }

    /**
     * Runs a command as the administrator ("root"), using the Control Hub's built-in su.
     * The command must not contain single quotes ('), because it is wrapped in them.
     */
    static String runAsRoot(String command, int timeoutMs) throws IOException {
        if (command.contains("'")) throw new IllegalArgumentException("command must not contain '");
        return send("su 0 sh -c '" + command + "'", timeoutMs);
    }

    /** Squashes command output onto one short line, for the log. */
    static String oneLine(String text) {
        String line = text.trim().replace("\r", "").replace("\n", " | ");
        return line.length() > 300 ? line.substring(0, 300) + "..." : line;
    }

    // ---------------------------------------------------------------------------------------------
    // The adb protocol
    //
    // Every adb message is a 24-byte header followed by some data. The header holds six numbers:
    // the command, two arguments, the data length, a checksum of the data, and the command with
    // every bit flipped (a simple check that the header is valid).
    //
    // A shell command takes these steps:
    //   we send CNXN ("connect")              -> the hub replies CNXN
    //   we send OPEN "shell:<command>"        -> the hub replies OKAY
    //   the hub sends WRTE (output) messages  -> we reply OKAY to each one
    //   the hub sends CLSE when it is done    -> we reply CLSE, and we are finished
    // ---------------------------------------------------------------------------------------------

    // The command names are four ASCII letters, stored as numbers.
    private static final int CNXN = 0x4e584e43;
    private static final int OPEN = 0x4e45504f;
    private static final int OKAY = 0x59414b4f;
    private static final int CLSE = 0x45534c43;
    private static final int WRTE = 0x45545257;
    private static final int AUTH = 0x48545541;

    private static final int ADB_VERSION = 0x01000000;
    private static final int MAX_MESSAGE_SIZE = 4096;
    private static final int OUR_STREAM_ID = 1;

    private static final class Message {
        int command;
        int arg0;
        int arg1;
        byte[] data;
    }

    private static String send(String command, int timeoutMs) throws IOException {
        // "step" records how far we got, so that an error message says where it went wrong.
        String step = "connecting to adb on " + HOST + ":" + PORT;
        long startTime = System.currentTimeMillis();

        try (Socket socket = new Socket()) {
            socket.connect(new InetSocketAddress(HOST, PORT), 2000);
            socket.setSoTimeout(timeoutMs);
            DataInputStream in = new DataInputStream(socket.getInputStream());
            OutputStream out = socket.getOutputStream();

            step = "saying hello (CNXN)";
            write(out, CNXN, ADB_VERSION, MAX_MESSAGE_SIZE, "host::\0".getBytes(StandardCharsets.US_ASCII));
            Message reply = read(in);
            if (reply.command == AUTH) {
                throw new IOException("adb asked for a key; this only works on a REV Control Hub");
            }
            if (reply.command != CNXN) {
                throw new IOException("unexpected adb reply 0x" + Integer.toHexString(reply.command));
            }

            step = "starting the shell (OPEN)";
            write(out, OPEN, OUR_STREAM_ID, 0, ("shell:" + command + "\0").getBytes(StandardCharsets.UTF_8));

            StringBuilder output = new StringBuilder();
            while (true) {
                Message message = read(in);
                if (message.command == WRTE) {
                    step = "reading the command's output";
                    output.append(new String(message.data, StandardCharsets.UTF_8));
                    write(out, OKAY, OUR_STREAM_ID, message.arg0, new byte[0]);
                } else if (message.command == CLSE) {
                    write(out, CLSE, OUR_STREAM_ID, message.arg0, new byte[0]);
                    return output.toString();
                } else if (message.command == OKAY) {
                    step = "waiting for the command to finish";
                }
                // Anything else is ignored.
            }
        } catch (IOException e) {
            long ms = System.currentTimeMillis() - startTime;
            throw new IOException(e.getClass().getSimpleName() + " after " + ms + " ms while " + step, e);
        }
    }

    private static void write(OutputStream out, int command, int arg0, int arg1, byte[] data) throws IOException {
        int checksum = 0;
        for (byte b : data) checksum += b & 0xff;

        ByteBuffer header = ByteBuffer.allocate(24).order(ByteOrder.LITTLE_ENDIAN);
        header.putInt(command).putInt(arg0).putInt(arg1)
                .putInt(data.length).putInt(checksum).putInt(~command);
        out.write(header.array());
        out.write(data);
        out.flush();
    }

    private static Message read(DataInputStream in) throws IOException {
        byte[] raw = new byte[24];
        in.readFully(raw);
        ByteBuffer header = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN);

        Message message = new Message();
        message.command = header.getInt();
        message.arg0 = header.getInt();
        message.arg1 = header.getInt();
        int length = header.getInt();
        header.getInt();                       // checksum: not checked
        int check = header.getInt();
        if (check != ~message.command) throw new IOException("bad adb message header");

        message.data = new byte[length];
        in.readFully(message.data);
        return message;
    }
}
