package stealthyplot.core;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import stealthyplot.core.Model.Robot;

/**
 * Short drives that each measure one thing about the robot. Every one stands alone, so any of them can be
 * skipped, and says how big a square of clear floor it needs.
 */
public final class Measure {
    public enum Test {
        DELAY("reaction delay"), WHEELS("wheel size"), SPIN("top speed, turning in place"), RUN("speeding up and stopping");
        public final String label;
        Test(String label) { this.label = label; }
        /** Side of the square it needs in meters, with the robot in it. */
        public double needs(Robot r) {
            double m = switch (this) {
                case DELAY -> r.length() + WAVE / Math.PI + SPARE;
                case WHEELS, SPIN -> Math.hypot(r.length(), r.width()) + SPARE;
                case RUN -> r.length() + SHORTEST + SPARE;
            };
            return Math.ceil(m * 10 - 1e-6) / 10;
        }
    }
    /** Room to spare, for a robot that stops worse than expected. */
    private static final double SPARE = 0.5;
    /** The shortest run that says anything, the longest that is any use, and the shortest that gets near top speed. */
    private static final double SHORTEST = 0.8, LONGEST = 4, FAST = 3.3;
    private static final double WAVE = 0.6, WAVE_TIME = 3, SLOW_SPIN = 3, TURNS = 3 * 2 * Math.PI, SETTLE = 0.4;

    public final Test test;
    private final Robot r;
    private final double home, began, travel, careful, ask;
    private double last, lastHeading, lastSpeed, lastSpin, still = Double.NaN, cutAt = Double.NaN;
    /** Turned according to the gyro and to the wheels, driven, and the speed it began to stop from. */
    private double turned, rolled, gone, cut;
    private final List<double[]> wave = new ArrayList<>(), whip = new ArrayList<>(), sprint = new ArrayList<>(), slow = new ArrayList<>();
    private final Map<String, Object> result = new LinkedHashMap<>();
    private boolean over;

    /** What to do now: forward along the way it first faced in m/s, and turning in rad/s. */
    public double v, omega;
    public String status = "";
    /** Why it was skipped or stopped early, or null. */
    public String failed;

    /** space is the side of the clear square in meters. A test that doesn't fit is over before it moves. */
    public Measure(Test test, Robot robot, double space, double now, double heading) {
        this.test = test;
        r = robot;
        home = lastHeading = heading;
        began = last = now;
        travel = Math.min(LONGEST, space - r.length() - SPARE);
        double motors = 4 * Math.min(r.maxTorque(), r.stallTorque()) * r.gearing() / r.wheelRadius() / r.mass();
        // Room is kept for stopping half as hard as the planner expects. What is asked for is what an auto would ask.
        careful = 0.5 * Math.min(r.grip() * 9.81, motors);
        ask = Math.min(PathPlan.accel(r), PathPlan.motorAccel(r, 0));
        if (!(space + 1e-6 >= test.needs(r))) {
            stop("");
            failed = "it needs a " + test.needs(r) + " m square and the space is set to " + space + " m.";
            status = "Skipped " + test.label + ": " + failed;
        }
    }

    /**
     * Call every loop. True once it is over.
     *
     * @param heading from the gyro
     * @param speed forward speed according to the wheels
     * @param spin turning speed according to the wheels
     * @param felt forward acceleration from a gyro that has proven itself, or NaN
     */
    public boolean update(double now, double heading, double speed, double spin, double felt, double volts) {
        if (over) return true;
        double dt = now - last, t = now - began;
        turned += PathPlan.wrap(heading - lastHeading);
        rolled += (spin + lastSpin) / 2 * dt;
        gone += (speed + lastSpeed) / 2 * dt;
        last = now; lastHeading = heading; lastSpeed = speed; lastSpin = spin;
        if (!Double.isFinite(heading + speed + spin)) return stop("The drivetrain stopped saying where it is.");
        if (t > 20) return stop("It took too long.");
        if (Math.abs(gone) > (test == Test.RUN ? travel : WAVE / Math.PI) + SPARE) return stop("It went farther than it should.");
        // Straight ahead is where it faced at the start.
        double back = Math.max(-2, Math.min(2, 3 * PathPlan.wrap(home - heading)));
        status = "Measuring " + test.label;
        v = omega = 0;
        return switch (test) {
            case DELAY -> delay(t, speed, back);
            case WHEELS -> wheels(now, t, spin);
            case SPIN -> spin(now, t, spin, volts);
            case RUN -> run(now, t, speed, back, felt, volts);
        };
    }

    private boolean delay(double t, double speed, double back) {
        v = wave(t);
        omega = back;
        wave.add(new double[] {t, speed});
        if (t <= WAVE_TIME + SETTLE) return false;
        double most = 0;
        for (double[] w : wave) most = Math.max(most, Math.abs(w[1]));
        if (most < 0.25 * WAVE) return stop("The robot didn't move.");
        result.put("lag", lag());
        return finish();
    }

    private boolean wheels(double now, double t, double spin) {
        if (Math.abs(turned) < TURNS && Double.isNaN(still)) {
            omega = Math.min(SLOW_SPIN, 0.3 + 4 * t);
            if (t > 3 && Math.abs(turned) < 1) return stop("The gyro didn't notice it turning.");
            return false;
        }
        if (!settled(now, spin)) return false;
        if (Math.abs(rolled) < 1) return stop("The wheels didn't notice it turning.");
        result.put("wheels", turned / rolled);
        return finish();
    }

    private boolean spin(double now, double t, double spin, double volts) {
        double lever = PathPlan.lever(r);
        if (t < 1.2 && Math.abs(turned) < 5 * Math.PI && Double.isNaN(still)) {
            omega = 1.2 * r.topSpeed() / lever;
            whip.add(new double[] {t, spin * lever, rolled * lever, turned, volts});
            return false;
        }
        if (!settled(now, spin)) return false;
        if (Math.abs(turned) < 1) return stop("It couldn't turn.");
        result.put("spinUp", spinUp());
        top(whip);
        return finish();
    }

    private boolean run(double now, double t, double speed, double back, double felt, double volts) {
        omega = back;
        if (Double.isNaN(cutAt)) {
            v = 1.2 * r.topSpeed();
            sprint.add(new double[] {t, speed, gone, felt, volts});
            if (gone + speed * speed / (2 * careful) + speed * 0.12 < travel && t < 3) return false;
            cut = speed;
            cutAt = now;
        }
        double q = now - cutAt;
        v = Math.max(0, cut - ask * q);
        slow.add(new double[] {q, speed, felt});
        if (v > 0 || !settled(now, speed)) return false;
        if (cut < 0.5) return stop("It couldn't speed up.");
        double most = 0;
        for (double[] z : sprint) most = Math.max(most, z[1]);
        boolean a = pace(sprint, 3, 0.15 * most, Math.min(0.85 * most, 0.5 * r.topSpeed()), 1, "accel"), b = pace(slow, 2, 0.85 * cut, 0.25 * cut, -1, "brake");
        // Without the gyro, wheels that slide look like a robot that stops.
        result.put("gyro", a && b);
        result.put("ask", ask);
        if (travel >= FAST) top(sprint);
        return finish();
    }

    private boolean finish() {
        // What the robot was set to, so using the numbers twice changes nothing. In mm, because this is rounded.
        result.put("radius", r.wheelRadius() * 1000);
        result.put("limit", r.topSpeed());
        over = true;
        v = omega = 0;
        status = "Measured " + test.label + ". Disable, then pick the next one or your auto.";
        return true;
    }
    private boolean stop(String why) { failed = why; status = "Measuring stopped. " + why; over = true; v = omega = 0; return true; }
    /** True once it has stood still for a moment. */
    private boolean settled(double now, double rate) {
        if (Math.abs(rate) > 0.05 || Double.isNaN(still)) still = now;
        return now - still > SETTLE;
    }

    /** What was measured, for the planner. Empty if it was skipped or stopped early. */
    public Map<String, Object> result() { return failed == null ? result : Map.of(); }

    private static double wave(double t) { return t <= 0 || t >= WAVE_TIME ? 0 : WAVE * Math.sin(2 * Math.PI * t); }

    /** How much later the wheels did what they were told. The size doesn't have to match, only the timing. */
    private double lag() {
        double best = 0, most = Double.NEGATIVE_INFINITY;
        for (double d = 0; d <= 0.3; d += 0.002) {
            double same = 0, size = 0;
            for (double[] w : wave) { double c = wave(w[0] - d); same += c * w[1]; size += c * c; }
            same /= Math.sqrt(Math.max(size, 1e-9));
            if (same > most) { most = same; best = d; }
        }
        return best;
    }

    /** Fits a line to columns a and b of rows from i to j, and returns its slope. */
    private static double slope(List<double[]> rows, int i, int j, int a, int b) {
        double n = j - i, sa = 0, sb = 0, saa = 0, sab = 0;
        for (double[] q : rows.subList(i, j)) { sa += q[a]; sb += q[b]; saa += q[a] * q[a]; sab += q[a] * q[b]; }
        return (n * sab - sa * sb) / Math.max(n * saa - sa * sa, 1e-9);
    }

    /** How hard it sped up while turning, in rad/s². The gyro is right even if the wheels slip. */
    private double spinUp() {
        int n = whip.size();
        double most = 0;
        double[] rate = new double[n];
        for (int i = 2; i < n; i++) { double[] a = whip.get(i - 2), b = whip.get(i); rate[i] = Math.abs(b[3] - a[3]) / Math.max(b[0] - a[0], 1e-6); most = Math.max(most, rate[i]); }
        int from = 0;
        while (from < n && rate[from] < 0.15 * most) from++;
        int to = from;
        while (to < n && rate[to] < 0.65 * most) to++;
        to = Math.max(to, Math.min(n, from + 5));
        // One curve through all of it. The steepest moment alone would mostly be uneven timing.
        List<double[]> rows = new ArrayList<>();
        double t0 = whip.get(from)[0];
        for (double[] q : whip.subList(from, to)) { double t = q[0] - t0; rows.add(new double[] {t, t * t, q[3], 0}); }
        double bend = slope(rows, 0, rows.size(), 0, 1);
        for (double[] q : rows) q[3] = q[1] - bend * q[0];
        return Math.abs(2 * slope(rows, 0, rows.size(), 3, 2));
    }

    /**
     * How hard it sped up (sign 1) or slowed down (sign -1) between two speeds. Rows are time, speed and more, with the
     * gyro in column g. True if the gyro had a say, since wheels that slip change speed faster than the robot does.
     */
    private boolean pace(List<double[]> rows, int g, double from, double to, int sign, String name) {
        int n = rows.size(), a = 0, b;
        while (a < n && sign * rows.get(a)[1] < sign * from) a++;
        b = a;
        while (b < n && sign * rows.get(b)[1] < sign * to) b++;
        b = Math.max(b, Math.min(n, a + 3));
        double rate = sign * slope(rows, a, b, 0, 1), sum = 0;
        int count = 0;
        for (double[] q : rows.subList(a, b)) if (Double.isFinite(q[g])) { sum += sign * q[g]; count++; }
        boolean gyro = count >= 3 && count == b - a;
        result.put(name, gyro ? Math.min(rate, sum / count) : rate);
        return gyro;
    }

    /**
     * Rows are time, speed, distance, anything, volts. Near the top, speeding up fades out in a straight line. This fits
     * v - v0 = A·t - k·x, so nothing has to be differentiated. The top speed is where it would fade to nothing.
     */
    private void top(List<double[]> rows) {
        int c = 0, n = rows.size();
        double most = 0;
        for (double[] q : rows) most = Math.max(most, q[1]);
        while (c < n && rows.get(c)[1] < 0.78 * most) c++;
        double tt = 0, tx = 0, xx = 0, tv = 0, xv = 0, volts = 0;
        for (int i = c; i < n; i++) {
            double t = rows.get(i)[0] - rows.get(c)[0], x = rows.get(c)[2] - rows.get(i)[2], v = rows.get(i)[1] - rows.get(c)[1];
            tt += t * t; tx += t * x; xx += x * x; tv += t * v; xv += x * v;
            volts += rows.get(i)[4] / (n - c);
        }
        double det = tt * xx - tx * tx, top = most;
        if (n - c >= 8 && det > 1e-9) {
            double fade = (tt * xv - tx * tv) / det, push = (xx * tv - tx * xv) / det, end = push / fade;
            if (fade > 0.3 && end > 0.9 * most) top = Math.min(end, 1.15 * most);
        }
        result.put("top", top);
        result.put("reached", most);
        result.put("volts", volts);
    }
}
