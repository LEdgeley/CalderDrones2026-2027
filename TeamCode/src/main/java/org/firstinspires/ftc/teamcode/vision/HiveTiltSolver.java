package org.firstinspires.ftc.teamcode.vision;

import java.util.Arrays;
import java.util.List;

/**
 * Works out the HIVE's tilt from where its tags' corners are in one camera image.
 *
 * One tag's angle is unreliable, because a small flat tag fits two different angles nearly equally
 * well. This uses every tag in view at once: it finds the tilt, and the place and direction of the
 * camera, that put all their corners closest to where the camera saw them (least squares). The
 * camera's height is known, which is what makes the tilt come out relative to the floor. The robot
 * rocking hardly matters, because the camera's pitch and roll are worked out too, not assumed.
 */
final class HiveTiltSolver {
    /** One tag seen: which it is, and its corners in pixels, in order round the tag from any of them. */
    static final class SeenTag {
        final HiveTarget.Cell cell;
        final int index;
        final double[][] corners;

        SeenTag(HiveTarget.Cell cell, int index, double[][] corners) {
            this.cell = cell;
            this.index = index;
            this.corners = corners;
        }
    }

    static final class Result {
        final double tiltDegrees, sdDegrees;
        /** How far the corners are from where this puts them, on average (pixels). */
        final double errorPixels;

        Result(double tiltDegrees, double sdDegrees, double errorPixels) {
            this.tiltDegrees = tiltDegrees;
            this.sdDegrees = sdDegrees;
            this.errorPixels = errorPixels;
        }
    }

    /** How far out a corner is likely to be (pixels). */
    private static final double CORNER_SD = 0.5;
    /** How far the robot is likely to rock (radians). It rules out answers that need the camera at an odd angle. */
    private static final double ROCK_SD = Math.toRadians(3.0);
    /** A solution with the corners further out than this on average is thrown away. */
    private static final double MAX_ERROR_PIXELS = 3.0;
    private static final int STEPS = 10, STARTS = 3;

    // What's being solved for: tilt, the camera's x and z from the axle, and its yaw, pitch and roll
    private static final int TILT = 0, X = 1, Z = 2, YAW = 3, PITCH = 4, ROLL = 5, UNKNOWNS = 6;
    /** How much each is changed by to find its slope (radians or metres). */
    private static final double NUDGE = 1e-5;

    private final double focalX, focalY, centreX, centreY;
    private final double height, pitch, roll;

    /**
     * @param cameraUp     the lens's height above the floor (metres)
     * @param pitchDegrees the camera's pitch on the robot, positive looking up
     * @param rollDegrees  right-hand rotation about its forward axis
     */
    HiveTiltSolver(double cameraUp, double pitchDegrees, double rollDegrees, int width, int height,
                   double horizontalFovDegrees, double verticalFovDegrees) {
        this.height = cameraUp - HiveGeometry.AXLE_HEIGHT;
        pitch = Math.toRadians(pitchDegrees);
        roll = Math.toRadians(rollDegrees);
        centreX = width / 2.0;
        centreY = height / 2.0;
        focalX = centreX / Math.tan(Math.toRadians(horizontalFovDegrees) / 2);
        focalY = centreY / Math.tan(Math.toRadians(verticalFovDegrees) / 2);
    }

    /** The tilt, or null if no tilt fits what was seen. */
    Result solve(List<SeenTag> tags) {
        if (tags.isEmpty()) return null;
        int n = 4 * tags.size();
        double[][] seen = new double[n][];
        for (int t = 0; t < tags.size(); t++) {
            for (int c = 0; c < 4; c++) seen[4 * t + c] = tags.get(t).corners[c];
        }

        // Which printed corner comes first, and which way round they go, isn't relied on: try all eight
        double[][][] orders = new double[8][][];
        for (int order = 0; order < 8; order++) orders[order] = pointsInOrder(tags, order);

        // Rough starting points all round the HIVE, keeping the few that fit best
        double[][] starts = new double[STARTS][];
        double[][][] startPoints = new double[STARTS][][];
        double[] startCosts = new double[STARTS];
        Arrays.fill(startCosts, Double.POSITIVE_INFINITY);
        for (int yaw = 0; yaw < 360; yaw += 30) {
            for (int tilt = -30; tilt <= 30; tilt += 20) {
                double[] guess = guess(tags.get(0), Math.toRadians(tilt), Math.toRadians(yaw));
                if (guess == null) continue;
                double best = Double.POSITIVE_INFINITY;
                double[][] bestPoints = null;
                for (double[][] points : orders) {
                    double cost = cost(guess, points, seen);
                    if (cost < best) {
                        best = cost;
                        bestPoints = points;
                    }
                }
                for (int i = 0; i < STARTS; i++) {
                    if (best >= startCosts[i]) continue;
                    for (int j = STARTS - 1; j > i; j--) {
                        starts[j] = starts[j - 1];
                        startPoints[j] = startPoints[j - 1];
                        startCosts[j] = startCosts[j - 1];
                    }
                    starts[i] = guess;
                    startPoints[i] = bestPoints;
                    startCosts[i] = best;
                    break;
                }
            }
        }

        double[] solution = null;
        double[][] points = null;
        double lowest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < STARTS; i++) {
            if (starts[i] == null) continue;
            double cost = refine(starts[i], startPoints[i], seen);
            if (cost < lowest) {
                lowest = cost;
                solution = starts[i];
                points = startPoints[i];
            }
        }
        if (solution == null) return null;
        double error = Math.sqrt(lowest / n) * CORNER_SD;
        if (error > MAX_ERROR_PIXELS) return null;
        double[] variance = solveLinear(normalMatrix(solution, points, seen, null), unit(TILT));
        if (variance == null || !(variance[TILT] > 0)) return null;
        return new Result(Math.toDegrees(solution[TILT]), Math.toDegrees(Math.sqrt(variance[TILT])), error);
    }

    /** Every tag's corners in the HIVE's plane, taking the seen ones to be in this order (0 to 7). */
    private static double[][] pointsInOrder(List<SeenTag> tags, int order) {
        double half = HiveGeometry.TAG_SIZE / 2;
        // Clockwise as printed, from the top left
        double[][] printed = {{-half, half}, {half, half}, {half, -half}, {-half, -half}};
        double[][] points = new double[4 * tags.size()][];
        for (int t = 0; t < tags.size(); t++) {
            for (int c = 0; c < 4; c++) {
                double[] corner = printed[(order % 4 + (order < 4 ? c : 4 - c)) % 4];
                points[4 * t + c] = HiveGeometry.inPlane(tags.get(t).cell, tags.get(t).index, corner[0], corner[1]);
            }
        }
        return points;
    }

    /** With this tilt and yaw, the camera's place that puts the tag's centre where it was seen, or null if none does. */
    private double[] guess(SeenTag tag, double tilt, double yaw) {
        double u = 0, v = 0;
        for (double[] corner : tag.corners) {
            u += corner[0] / 4;
            v += corner[1] / 4;
        }
        double[] unknowns = {tilt, 0, 0, yaw, pitch, roll};
        double[][] axes = axes(unknowns);
        double a = (u - centreX) / focalX, b = (v - centreY) / focalY;
        double[] ray = new double[3];
        for (int i = 0; i < 3; i++) ray[i] = axes[0][i] * a + axes[1][i] * b + axes[2][i];
        double[] centre = place(HiveGeometry.inPlane(tag.cell, tag.index, 0, 0), tilt);
        double distance = (centre[1] - height) / ray[1];
        if (!(distance > 0)) return null;
        unknowns[X] = centre[0] - distance * ray[0];
        unknowns[Z] = centre[2] - distance * ray[2];
        return unknowns;
    }

    /** A point in the HIVE's plane, in space, from the axle. */
    private static double[] place(double[] point, double tilt) {
        double cos = Math.cos(tilt), sin = Math.sin(tilt);
        return new double[] {point[0], point[1] * sin - HiveGeometry.TAG_OUT * cos,
                point[1] * cos + HiveGeometry.TAG_OUT * sin};
    }

    /** The camera's right, down and forward directions. */
    private static double[][] axes(double[] p) {
        double cy = Math.cos(p[YAW]), sy = Math.sin(p[YAW]);
        double cp = Math.cos(p[PITCH]), sp = Math.sin(p[PITCH]);
        double cr = Math.cos(p[ROLL]), sr = Math.sin(p[ROLL]);
        double[] right = {cy, 0, -sy};
        double[] down = {-sy * sp, -cp, -cy * sp};
        double[] forward = {-sy * cp, sp, -cy * cp};
        double[] rolledRight = new double[3], rolledDown = new double[3];
        for (int i = 0; i < 3; i++) {
            rolledRight[i] = right[i] * cr + down[i] * sr;
            rolledDown[i] = down[i] * cr - right[i] * sr;
        }
        return new double[][] {rolledRight, rolledDown, forward};
    }

    /**
     * How far each corner is from where it was seen, then the camera's rocking, each over its likely
     * error. False if the tags can't be seen from there.
     */
    private boolean residuals(double[] p, double[][] points, double[][] seen, double[] out) {
        double cos = Math.cos(p[TILT]), sin = Math.sin(p[TILT]);
        // The tags' faces point out of the plane, so the camera has to be on that side of it
        if (p[Z] * sin - height * cos <= HiveGeometry.TAG_OUT) return false;
        double[][] axes = axes(p);
        for (int i = 0; i < points.length; i++) {
            double x = points[i][0] - p[X];
            double y = points[i][1] * sin - HiveGeometry.TAG_OUT * cos - height;
            double z = points[i][1] * cos + HiveGeometry.TAG_OUT * sin - p[Z];
            double depth = axes[2][0] * x + axes[2][1] * y + axes[2][2] * z;
            if (depth < 0.05) return false;
            double u = centreX + focalX * (axes[0][0] * x + axes[0][1] * y + axes[0][2] * z) / depth;
            double v = centreY + focalY * (axes[1][0] * x + axes[1][1] * y + axes[1][2] * z) / depth;
            out[2 * i] = (u - seen[i][0]) / CORNER_SD;
            out[2 * i + 1] = (v - seen[i][1]) / CORNER_SD;
        }
        out[2 * points.length] = (p[PITCH] - pitch) / ROCK_SD;
        out[2 * points.length + 1] = (p[ROLL] - roll) / ROCK_SD;
        return true;
    }

    private double cost(double[] p, double[][] points, double[][] seen) {
        double[] r = new double[2 * points.length + 2];
        return residuals(p, points, seen, r) ? sumOfSquares(r) : Double.POSITIVE_INFINITY;
    }

    private static double sumOfSquares(double[] r) {
        double sum = 0;
        for (double v : r) sum += v * v;
        return sum;
    }

    /** Improves p in place (Levenberg-Marquardt) and returns its cost. */
    private double refine(double[] p, double[][] points, double[][] seen) {
        double cost = cost(p, points, seen);
        double damping = 1e-3;
        for (int step = 0; step < STEPS && cost < Double.POSITIVE_INFINITY; step++) {
            double[] gradient = new double[UNKNOWNS];
            double[][] normal = normalMatrix(p, points, seen, gradient);
            boolean better = false;
            for (int attempt = 0; attempt < 5 && !better; attempt++) {
                double[][] damped = new double[UNKNOWNS][];
                for (int i = 0; i < UNKNOWNS; i++) {
                    damped[i] = normal[i].clone();
                    damped[i][i] *= 1 + damping;
                }
                double[] change = solveLinear(damped, gradient);
                if (change == null) return cost;
                double[] next = new double[UNKNOWNS];
                for (int i = 0; i < UNKNOWNS; i++) next[i] = p[i] - change[i];
                double nextCost = cost(next, points, seen);
                if (nextCost < cost) {
                    boolean done = cost - nextCost < 1e-4 * cost;
                    System.arraycopy(next, 0, p, 0, UNKNOWNS);
                    cost = nextCost;
                    damping /= 5;
                    better = true;
                    if (done) return cost;
                } else {
                    damping *= 10;
                }
            }
            if (!better) break;
        }
        return cost;
    }

    /** J'J, and J'r into gradient if it isn't null, for the residuals' slopes J at p. */
    private double[][] normalMatrix(double[] p, double[][] points, double[][] seen, double[] gradient) {
        int n = 2 * points.length + 2;
        double[] base = new double[n];
        residuals(p, points, seen, base);
        double[][] slopes = new double[UNKNOWNS][n];
        for (int j = 0; j < UNKNOWNS; j++) {
            double[] nudged = p.clone();
            nudged[j] += NUDGE;
            residuals(nudged, points, seen, slopes[j]);
            for (int i = 0; i < n; i++) slopes[j][i] = (slopes[j][i] - base[i]) / NUDGE;
        }
        double[][] normal = new double[UNKNOWNS][UNKNOWNS];
        for (int j = 0; j < UNKNOWNS; j++) {
            for (int k = 0; k <= j; k++) {
                double sum = 0;
                for (int i = 0; i < n; i++) sum += slopes[j][i] * slopes[k][i];
                normal[j][k] = sum;
                normal[k][j] = sum;
            }
            if (gradient != null) {
                for (int i = 0; i < n; i++) gradient[j] += slopes[j][i] * base[i];
            }
        }
        return normal;
    }

    private static double[] unit(int index) {
        double[] v = new double[UNKNOWNS];
        v[index] = 1;
        return v;
    }

    /** x with a x = b (Gaussian elimination, leaving both as they were), or null if there isn't one. */
    private static double[] solveLinear(double[][] a, double[] b) {
        int n = b.length;
        double[][] m = new double[n][];
        for (int i = 0; i < n; i++) {
            m[i] = Arrays.copyOf(a[i], n + 1);
            m[i][n] = b[i];
        }
        for (int c = 0; c < n; c++) {
            int pivot = c;
            for (int r = c + 1; r < n; r++) if (Math.abs(m[r][c]) > Math.abs(m[pivot][c])) pivot = r;
            double[] swap = m[c];
            m[c] = m[pivot];
            m[pivot] = swap;
            if (!(Math.abs(m[c][c]) > 1e-12)) return null;
            for (int r = c + 1; r < n; r++) {
                double f = m[r][c] / m[c][c];
                for (int k = c; k <= n; k++) m[r][k] -= f * m[c][k];
            }
        }
        double[] x = new double[n];
        for (int r = n - 1; r >= 0; r--) {
            double sum = m[r][n];
            for (int k = r + 1; k < n; k++) sum -= m[r][k] * x[k];
            x[r] = sum / m[r][r];
        }
        return x;
    }

    /**
     * The tilt (degrees) from one tag's 3D pose, for when the Limelight sends no corners: the camera's
     * height above the floor is known, and this is the tilt that puts it there. NaN if none does.
     *
     * @param down metres the camera is below the tag's centre, measured down the tag's face
     * @param out  metres it is in front of the tag's face
     */
    double tiltFromTag(HiveTarget.Cell cell, double down, double out) {
        // height = along * sin(tilt) - away * cos(tilt)
        double along = HiveGeometry.side(cell) * (HiveGeometry.TAG_ALONG - down);
        double away = HiveGeometry.TAG_OUT + out;
        double reach = Math.hypot(along, away);
        if (Math.abs(height) > reach) return Double.NaN;
        double turn = Math.atan2(away, along), lift = Math.asin(height / reach);
        double a = wrapDegrees(turn + lift), b = wrapDegrees(turn + Math.PI - lift);
        return Math.abs(a) < Math.abs(b) ? a : b;
    }

    private static double wrapDegrees(double radians) {
        return Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
    }
}
