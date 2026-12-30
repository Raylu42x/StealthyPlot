package stealthyplot.core;

import java.util.ArrayList;
import java.util.List;
import stealthyplot.core.Model.*;

/** Path and speed planner. Line-for-line port of web/src/core/path.ts: change both together. */
public final class PathPlan {
    private static final double EPS = 1e-9;

    public int n;
    public double length, time;
    public double[] x, y, h, dir, s, v, t, w;
    public int[] anchors;
    public boolean spin;

    public record Sample(double x, double y, double h, double v, double dir, double w, double s) {}

    private PathPlan() {}

    public static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
    private static double clamp(double v, double a, double b) { return Math.min(b, Math.max(a, v)); }
    private static double dist(double[] a, double[] b) { return Math.hypot(b[0] - a[0], b[1] - a[1]); }

    /** [segment][0 = out, 1 = in][x, y] */
    static double[][][] handles(Start start, XY startOut, List<Point> pts) {
        int m = pts.size() + 1, last = m - 1;
        double[][] p = new double[m][], outs = new double[m][], ins = new double[m][];
        p[0] = new double[] {start.x(), start.y()};
        outs[0] = arr(startOut);
        for (int i = 1; i < m; i++) {
            Point q = pts.get(i - 1);
            p[i] = new double[] {q.x(), q.y()};
            outs[i] = arr(q.out());
            ins[i] = arr(q.in());
        }
        if (m > 1 && start.speed() > (outs[0] != null ? 0.3 : 0.05)) {
            // Arriving on the move: keep going the same way. A saved handle only gives its length, if it points about right.
            double d = outs[0] != null && Math.abs(wrap(Math.atan2(outs[0][1], outs[0][0]) - start.dir())) <= 0.35 ? Math.hypot(outs[0][0], outs[0][1]) : dist(p[0], p[1]) * 0.4;
            outs[0] = new double[] {Math.cos(start.dir()) * d, Math.sin(start.dir()) * d};
        }
        for (int i = 1; i < m - 1; i++) {
            if (outs[i] != null && ins[i] != null) continue;
            double a = dist(p[i - 1], p[i]), b = dist(p[i], p[i + 1]), dx, dy;
            if (outs[i] != null) { dx = outs[i][0]; dy = outs[i][1]; }
            else if (ins[i] != null) { dx = -ins[i][0]; dy = -ins[i][1]; }
            else {
                double wa = b / Math.max(a, EPS), wb = a / Math.max(b, EPS);
                dx = (p[i][0] - p[i - 1][0]) * wa + (p[i + 1][0] - p[i][0]) * wb;
                dy = (p[i][1] - p[i - 1][1]) * wa + (p[i + 1][1] - p[i][1]) * wb;
            }
            double g = Math.hypot(dx, dy);
            if (g < EPS) { dx = 1; dy = 0; } else { dx /= g; dy /= g; }
            if (outs[i] == null) outs[i] = new double[] {dx * b * 0.38, dy * b * 0.38};
            if (ins[i] == null) ins[i] = new double[] {-dx * a * 0.38, -dy * a * 0.38};
        }
        if (last > 0) {
            if (ins[last] == null) {
                double fx = p[last - 1][0], fy = p[last - 1][1];
                if (outs[last - 1] != null) { fx += outs[last - 1][0]; fy += outs[last - 1][1]; }
                ins[last] = new double[] {(fx - p[last][0]) * 0.38, (fy - p[last][1]) * 0.38};
            }
            if (outs[0] == null) outs[0] = new double[] {(p[1][0] + ins[1][0] - p[0][0]) * 0.38, (p[1][1] + ins[1][1] - p[0][1]) * 0.38};
        }
        double[][][] r = new double[last][][];
        for (int i = 0; i < last; i++) r[i] = new double[][] {outs[i], ins[i + 1]};
        return r;
    }
    private static double[] arr(XY q) { return q == null ? null : new double[] {q.x(), q.y()}; }

    static double lever(Robot r) { return Math.hypot(r.wheelbase(), r.trackwidth()) / 2; }
    static double accel(Robot r) { return r.grip() * 9.81 * r.effort(); }
    public static double top(Robot r) { return r.topSpeed() * r.effort(); }
    static double spinCost(Robot r) { return r.moi() / (r.mass() * lever(r)); }
    static double motorAccel(Robot r, double wheelSpeed) {
        double torque = Math.min(r.maxTorque(), r.stallTorque() * Math.max(0, 1 - wheelSpeed / r.topSpeed()));
        return (4 * torque * r.gearing()) / r.wheelRadius() / r.mass() * r.effort();
    }

    private static double slope(List<double[]> k, int i) { return (k.get(i + 1)[1] - k.get(i)[1]) / Math.max(k.get(i + 1)[0] - k.get(i)[0], EPS); }
    private static double tangent(List<double[]> k, int i) {
        if (i == 0 || i == k.size() - 1) return 0;
        double a = slope(k, i - 1), b = slope(k, i);
        return a * b <= 0 ? 0 : (2 * a * b) / (a + b);
    }
    private static double pchip(List<double[]> k, double x) {
        int n = k.size();
        if (n == 1 || x <= k.get(0)[0]) return k.get(0)[1];
        if (x >= k.get(n - 1)[0]) return k.get(n - 1)[1];
        int i = 0;
        while (i < n - 2 && x > k.get(i + 1)[0]) i++;
        double h = k.get(i + 1)[0] - k.get(i)[0], u = (x - k.get(i)[0]) / h, u2 = u * u, u3 = u2 * u;
        return (2 * u3 - 3 * u2 + 1) * k.get(i)[1] + (u3 - 2 * u2 + u) * h * tangent(k, i)
            + (-2 * u3 + 3 * u2) * k.get(i + 1)[1] + (u3 - u2) * h * tangent(k, i + 1);
    }

    private void make(int count) {
        n = count;
        x = new double[n]; y = new double[n]; h = new double[n]; dir = new double[n];
        s = new double[n]; v = new double[n]; t = new double[n]; w = new double[n];
    }

    public static PathPlan drive(Start start, Drive drive, Robot robot, Field field) {
        List<Point> pts = drive.points();
        int m = pts.size() + 1;
        double[][] p = new double[m][];
        p[0] = new double[] {start.x(), start.y()};
        double chord = 0;
        for (int i = 1; i < m; i++) { p[i] = new double[] {pts.get(i - 1).x(), pts.get(i - 1).y()}; chord += dist(p[i - 1], p[i]); }
        if (pts.isEmpty() || chord < 0.02) return spin(start, drive, robot);

        double[][][] hs = handles(start, drive.startOut(), pts);
        int[] counts = new int[hs.length];
        int total = 1;
        for (int i = 0; i < hs.length; i++) { counts[i] = (int) clamp(Math.ceil(dist(p[i], p[i + 1]) / 0.04), 12, 160); total += counts[i]; }
        PathPlan r = new PathPlan();
        r.make(total);
        int n = r.n, idx = 0;
        double[] k = new double[n];
        r.anchors = new int[hs.length + 1];
        for (int seg = 0; seg < hs.length; seg++) {
            double ax = p[seg][0], ay = p[seg][1], dx0 = p[seg + 1][0], dy0 = p[seg + 1][1];
            double bx = ax + hs[seg][0][0], by = ay + hs[seg][0][1], cx = dx0 + hs[seg][1][0], cy = dy0 + hs[seg][1][1];
            int c = counts[seg];
            for (int j = seg == 0 ? 0 : 1; j <= c; j++) {
                double u = (double) j / c, q = 1 - u;
                r.x[idx] = q * q * q * ax + 3 * q * q * u * bx + 3 * q * u * u * cx + u * u * u * dx0;
                r.y[idx] = q * q * q * ay + 3 * q * q * u * by + 3 * q * u * u * cy + u * u * u * dy0;
                double dx = 3 * (q * q * (bx - ax) + 2 * q * u * (cx - bx) + u * u * (dx0 - cx));
                double dy = 3 * (q * q * (by - ay) + 2 * q * u * (cy - by) + u * u * (dy0 - cy));
                double ex = 6 * (q * (cx - 2 * bx + ax) + u * (dx0 - 2 * cx + bx));
                double ey = 6 * (q * (cy - 2 * by + ay) + u * (dy0 - 2 * cy + by));
                double sp = Math.hypot(dx, dy);
                if (sp > 1e-6) {
                    r.dir[idx] = Math.atan2(dy, dx);
                    k[idx] = Math.abs(dx * ey - dy * ex) / (sp * sp * sp);
                } else {
                    r.dir[idx] = idx > 0 ? r.dir[idx - 1] : Math.atan2(dy0 - ay, dx0 - ax);
                    k[idx] = 0;
                }
                if (idx > 0) r.s[idx] = r.s[idx - 1] + Math.hypot(r.x[idx] - r.x[idx - 1], r.y[idx] - r.y[idx - 1]);
                idx++;
            }
            r.anchors[seg + 1] = idx - 1;
        }
        double[] x = r.x, y = r.y, h = r.h, s = r.s, v = r.v, t = r.t, w = r.w;
        double len = s[n - 1];

        if (drive.aim() != null) {
            Aim a = drive.aim();
            double blend = Math.min(1.2, len / 2);
            double prev = Math.atan2(a.y() - y[0], a.x() - x[0]) + a.offset(), off = wrap(start.h() - prev);
            for (int i = 0; i < n; i++) {
                prev += wrap(Math.atan2(a.y() - y[i], a.x() - x[i]) + a.offset() - prev);
                double u = clamp(s[i] / blend, 0, 1);
                h[i] = prev + off * (1 - u * u * (3 - 2 * u));
            }
        } else {
            List<double[]> keys = new ArrayList<>();
            keys.add(new double[] {0, start.h()});
            for (int i = 0; i < pts.size(); i++) {
                double at = s[r.anchors[i + 1]];
                double[] l = keys.get(keys.size() - 1);
                if (pts.get(i).h() != null && at > l[0] + 1e-6) keys.add(new double[] {at, l[1] + wrap(pts.get(i).h() - l[1])});
            }
            for (int i = 0; i < n; i++) h[i] = pchip(keys, s[i]);
        }
        double[] h1 = new double[n], h2 = new double[n];
        for (int i = 0; i < n; i++) { int a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); h1[i] = (h[b] - h[a]) / Math.max(s[b] - s[a], EPS); }
        for (int i = 0; i < n; i++) { int a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); h2[i] = Math.abs((h1[b] - h1[a]) / Math.max(s[b] - s[a], EPS)); }
        for (int i = 0; i < n; i++) h1[i] = Math.abs(h1[i]);

        double lever = lever(robot), spinCost = spinCost(robot), topV = top(robot);
        double cap = drive.maxSpeed() == null ? Double.POSITIVE_INFINITY : drive.maxSpeed();
        double base = drive.maxAccel() == null ? accel(robot) : Math.min(accel(robot), drive.maxAccel());
        double[] acc = new double[n];
        double half = Math.min(robot.length(), robot.width()) / 2;
        for (int i = 0; i < n; i++) {
            acc[i] = base;
            double vm = Math.min(cap, topV / (1 + lever * h1[i])), f = s[i] / len;
            for (Zone z : drive.zones()) if (f >= z.from() && f <= z.to()) {
                if (z.maxAccel() != null) acc[i] = Math.min(acc[i], Math.max(z.maxAccel(), 0.1));
                if (z.maxSpeed() != null) vm = Math.min(vm, Math.max(z.maxSpeed(), 0.05));
                if (z.maxSpin() != null) vm = Math.min(vm, Math.max(z.maxSpin(), 0.05) / Math.max(h1[i], EPS));
            }
            vm = Math.min(vm, Math.sqrt(acc[i] / Math.max(k[i] + spinCost * h2[i], EPS)));
            for (Shape z : field.shapes()) {
                if (z.kind().equals("slow") && Math.abs(x[i] - z.x()) < z.w() / 2 + half && Math.abs(y[i] - z.y()) < z.h() / 2 + half) vm = Math.min(vm, z.speed());
            }
            v[i] = vm;
        }
        for (int i = 0; i < pts.size(); i++) if (pts.get(i).speed() != null) { int a = r.anchors[i + 1]; v[a] = Math.min(v[a], Math.max(pts.get(i).speed(), 0.05)); }
        v[0] = Math.min(v[0], Math.max(0, start.speed()));
        v[n - 1] = Math.min(v[n - 1], Math.max(0, drive.endSpeed()));
        for (int i = 0; i < n - 1; i++) {
            double motor = motorAccel(robot, v[i] * (1 + lever * h1[i])) / (1 + spinCost * h1[i]);
            double a = Math.min(grip(acc[i], spinCost, k[i], h1[i], h2[i], v[i]), motor);
            v[i + 1] = Math.min(v[i + 1], Math.sqrt(v[i] * v[i] + 2 * a * (s[i + 1] - s[i])));
        }
        double brake = motorAccel(robot, 0);
        for (int i = n - 1; i > 0; i--) {
            double a = Math.min(grip(acc[i], spinCost, k[i], h1[i], h2[i], v[i]), brake / (1 + spinCost * h1[i]));
            v[i - 1] = Math.min(v[i - 1], Math.sqrt(v[i] * v[i] + 2 * a * (s[i] - s[i - 1])));
        }
        for (int i = 1; i < n; i++) t[i] = t[i - 1] + (2 * (s[i] - s[i - 1])) / Math.max(v[i] + v[i - 1], 0.02);
        for (int i = 0; i < n; i++) { int a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); w[i] = (h[b] - h[a]) / Math.max(t[b] - t[a], EPS); }
        w[0] = 0;
        if (drive.endSpeed() <= 0) w[n - 1] = 0;
        r.length = len;
        r.time = t[n - 1];
        return r;
    }

    private static double grip(double acc, double spinCost, double k, double h1, double h2, double v) {
        double b = acc - spinCost * h2 * v * v, c = v * v * k;
        if (b <= c) return 0;
        double q = spinCost * h1;
        return (b * b - c * c) / (b * q + Math.sqrt(b * b - c * c + q * q * c * c));
    }

    private static PathPlan spin(Start start, Drive drive, Robot robot) {
        double goal = start.h();
        if (drive.aim() != null) goal = Math.atan2(drive.aim().y() - start.y(), drive.aim().x() - start.x()) + drive.aim().offset();
        else if (!drive.points().isEmpty() && drive.points().get(drive.points().size() - 1).h() != null) goal = drive.points().get(drive.points().size() - 1).h();
        double d = wrap(goal - start.h()), dd = Math.abs(d), sign = Math.signum(d);
        double a = Math.min(accel(robot), motorAccel(robot, 0)) / spinCost(robot), wm = top(robot) / lever(robot);
        double ta = Math.min(wm / a, Math.sqrt(dd / a)), peak = a * ta, total = dd < 1e-4 ? 0 : ta + dd / Math.max(peak, EPS);
        PathPlan r = new PathPlan();
        r.make(41);
        r.spin = true;
        r.time = total;
        r.anchors = new int[drive.points().size() + 1];
        for (int i = 1; i < r.anchors.length; i++) r.anchors[i] = r.n - 1;
        for (int i = 0; i < r.n; i++) {
            double t = total * i / (r.n - 1), p, w;
            if (t < ta) { p = a * t * t / 2; w = a * t; }
            else if (t < total - ta) { p = a * ta * ta / 2 + peak * (t - ta); w = peak; }
            else { double q = total - t; p = dd - a * q * q / 2; w = a * q; }
            r.x[i] = start.x(); r.y[i] = start.y(); r.dir[i] = start.dir();
            r.t[i] = t; r.h[i] = start.h() + sign * p; r.w[i] = sign * w;
        }
        return r;
    }

    public Sample at(double time) {
        int lo = 0, hi = n - 1;
        if (time <= 0) hi = 0;
        else if (time >= this.time) lo = hi;
        else while (hi - lo > 1) { int m = (lo + hi) >>> 1; if (t[m] <= time) lo = m; else hi = m; }
        double span = t[hi] - t[lo], u = span > EPS ? (time - t[lo]) / span : 0;
        return new Sample(mix(x, lo, hi, u), mix(y, lo, hi, u), mix(h, lo, hi, u), mix(v, lo, hi, u), dir[lo] + wrap(dir[hi] - dir[lo]) * u, mix(w, lo, hi, u), mix(s, lo, hi, u));
    }
    private static double mix(double[] a, int lo, int hi, double u) { return a[lo] + (a[hi] - a[lo]) * u; }
}
