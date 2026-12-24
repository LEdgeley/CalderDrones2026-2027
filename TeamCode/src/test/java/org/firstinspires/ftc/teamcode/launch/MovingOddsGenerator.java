package org.firstinspires.ftc.teamcode.launch;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.helpers.Units;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.Random;
import java.util.stream.IntStream;

/**
 * Works out MovingOddsData: how much driving changes the chance that a Pollen and a Nectar both score,
 * against standing still in the same place. Run main() with the file to write, e.g.
 * src/main/java/org/firstinspires/ftc/teamcode/launch/MovingOddsData.java. It takes about a minute.
 * Run it again when the launchers, LaunchModel or the spreads below change.
 */
public class MovingOddsGenerator {
    // Shot-to-shot spreads (standard deviations). ESTIMATES, as in the sim's Data/sim_physics.json: not
    // measured yet. Change them there too.
    static final double SPEED_SD = 0.01, ELEVATION_SD = 1.0, AZIMUTH_SD = 0.5;
    // How well the robot knows its velocity (m/s, and more per m/s) and holds the aim (degrees, and more per m/s
    // across the CELL, which is what turns it). The aim's are from launches in the sim (BiobuzzHub.MovingShots).
    static final double VELOCITY_SD = 0.02, VELOCITY_SD_PER_SPEED = 0.05;
    static final double HEADING_SD = 0.5, HEADING_SD_PER_SPEED = 3.5;

    private static final int SHOTS = 2000;
    /** The CELL from square on and from either side of it. The worst is kept. */
    private static final double[] BEARINGS = {-35, 0, 35};

    private static final RpmTable POLLEN = new RpmTable(LaunchModel.Launcher.POLLEN);
    private static final RpmTable NECTAR = new RpmTable(LaunchModel.Launcher.NECTAR);

    /** The chance (0..1) both score, driving at these speeds (m/s) towards the CELL and to the right. */
    static double chance(double metres, double bearing, double approach, double right, int shots) {
        double angle = Math.toRadians(bearing);
        double toX = -Math.sin(angle), toY = Math.cos(angle);
        double vx = approach * toX + right * toY, vy = approach * toY - right * toX;
        double x = -metres * toX, y = -metres * toY, still = Math.atan2(toY, toX);
        double speed = Math.hypot(vx, vy);
        double velocitySd = speed > 0 ? VELOCITY_SD + VELOCITY_SD_PER_SPEED * speed : 0;
        double headingSd = Math.toRadians(HEADING_SD + HEADING_SD_PER_SPEED * Math.abs(right));
        MovingShot shot = new MovingShot(POLLEN, NECTAR);
        Random random = new Random(20261224);  // the same errors everywhere, so the table is smooth
        int both = 0;
        for (int i = 0; i < shots; i++) {
            double readX = vx + random.nextGaussian() * velocitySd, readY = vy + random.nextGaussian() * velocitySd;
            double headingError = random.nextGaussian() * headingSd;
            aim(shot, x, y, still, readX, readY, 0);
            aim(shot, x, y, shot.heading(), readX, readY, shot.turnRate());
            Pose pose = pose(x, y, shot.heading() + headingError);
            Velocity velocity = velocity(vx, vy, shot.turnRate());
            boolean pollen = ShotSimulator.scores(LaunchModel.Launcher.POLLEN, shot.pollenRpm(), error(random), pose, velocity);
            boolean nectar = ShotSimulator.scores(LaunchModel.Launcher.NECTAR, shot.nectarRpm(), error(random), pose, velocity);
            if (pollen && nectar) both++;
        }
        return both / (double) shots;
    }

    private static void aim(MovingShot shot, double x, double y, double heading, double vx, double vy, double omega) {
        shot.update(new double[] {0, 0}, heading, pose(x, y, heading), velocity(vx, vy, omega), 1.0, 0);
    }

    private static ShotSimulator.Error error(Random random) {
        return new ShotSimulator.Error(random.nextGaussian() * SPEED_SD, random.nextGaussian() * ELEVATION_SD,
                random.nextGaussian() * AZIMUTH_SD);
    }

    private static Pose pose(double x, double y, double heading) {
        return new Pose(Units.metresToInches(x), Units.metresToInches(y), heading);
    }

    private static Velocity velocity(double x, double y, double omega) {
        return new Velocity(Units.metresToInches(x), Units.metresToInches(y), omega);
    }

    /** The percentage of the standing chance that's left, from the worst bearing. */
    static int percent(double metres, double approach, double right, int shots) {
        double worst = Double.MAX_VALUE;
        for (double bearing : BEARINGS) {
            double still = chance(metres, bearing, 0, 0, shots);
            worst = Math.min(worst, chance(metres, bearing, approach, right, shots) / still);
        }
        return (int) Math.min(255, Math.round(100 * worst));
    }

    public static void main(String[] args) throws IOException {
        int d = MovingOdds.DISTANCES, s = MovingOdds.SPEEDS;
        int[] table = IntStream.range(0, d * s * s).parallel().map(i -> percent(
                MovingOdds.MIN_DISTANCE + i / (s * s) * MovingOdds.DISTANCE_STEP,
                (i / s % s) * MovingOdds.SPEED_STEP - MovingOdds.MAX_SPEED,
                (i % s) * MovingOdds.SPEED_STEP - MovingOdds.MAX_SPEED, SHOTS)).toArray();
        StringBuilder out = new StringBuilder("package org.firstinspires.ftc.teamcode.launch;\n\n"
                + "/**\n * Generated by MovingOddsGenerator (in the tests). Don't edit: run it again when the launchers,\n"
                + " * LaunchModel or the spreads change.\n *\n"
                + " * The chance a Pollen and a Nectar both score while driving, as a percentage of the chance from the same\n"
                + " * place standing still. A block for each distance from the CELL; in it a row for each speed towards the\n"
                + " * CELL (backing away first) and a column for each speed across it (left first). MovingOdds has the steps.\n"
                + " */\nfinal class MovingOddsData {\n    static final int[] PERCENT = {\n");
        for (int i = 0; i < table.length; i++) {
            if (i % (s * s) == 0) {
                out.append(String.format("            // %.1f m%n", MovingOdds.MIN_DISTANCE + i / (s * s) * MovingOdds.DISTANCE_STEP));
            }
            out.append(i % s == 0 ? "            " : " ").append(String.format("%3d,", table[i])).append(i % s == s - 1 ? "\n" : "");
        }
        out.append("    };\n\n    private MovingOddsData() {\n    }\n}\n");
        Files.write(Paths.get(args[0]), out.toString().getBytes(StandardCharsets.UTF_8));
    }
}
