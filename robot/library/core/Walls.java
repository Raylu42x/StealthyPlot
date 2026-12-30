package stealthyplot.core;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import stealthyplot.core.Model.*;

/** Finds a way around walls. Port of web/src/core/collide.ts and routeAround in optimize.ts. */
public final class Walls {
    private Walls() {}

    /** How deep the bumpers go into a wall, 0 when clear. */
    static double depth(double px, double py, double ph, Robot r, Shape z) {
        double hl = r.length() / 2, hw = r.width() / 2, c = Math.cos(ph), s = Math.sin(ph), ac = Math.abs(c), as = Math.abs(s);
        double dx = z.x() - px, dy = z.y() - py, ex = z.w() / 2, ey = z.h() / 2;
        double d = Math.min(ex + hl * ac + hw * as - Math.abs(dx), ey + hl * as + hw * ac - Math.abs(dy));
        d = Math.min(d, hl + ex * ac + ey * as - Math.abs(dx * c + dy * s));
        d = Math.min(d, hw + ex * as + ey * ac - Math.abs(-dx * s + dy * c));
        return Math.max(0, d);
    }

    static boolean hits(PathPlan p, Robot r, Field f, double allow) {
        for (int i = 0; i < p.n; i += 2) for (Shape z : f.shapes()) if (z.kind().equals("wall") && depth(p.x[i], p.y[i], p.h[i], r, z) > allow) return true;
        return false;
    }

    /** Points to pass through on the way: empty when the straight line is clear, null when there is no way. */
    static List<XY> around(double fx, double fy, double tx, double ty, Robot robot, Field field) {
        double r = Math.hypot(robot.length(), robot.width()) / 2 + 0.03;
        List<Shape> walls = field.shapes().stream().filter(z -> z.kind().equals("wall")).toList();
        XY from = new XY(fx, fy), to = new XY(tx, ty);
        if (free(from, to, walls, r)) return List.of();
        List<XY> nodes = new ArrayList<>(List.of(from, to));
        for (Shape z : walls) for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            XY p = new XY(z.x() + sx * (z.w() / 2 + r), z.y() + sy * (z.h() / 2 + r));
            boolean ok = p.x() > r && p.y() > r && p.x() < field.length() - r && p.y() < field.width() - r;
            for (Shape q : walls) if (q != z && inside(q, p, r - 0.01)) ok = false;
            if (ok) nodes.add(p);
        }
        int m = nodes.size();
        double[] dist = new double[m];
        int[] prev = new int[m];
        boolean[] seen = new boolean[m];
        Arrays.fill(dist, Double.POSITIVE_INFINITY);
        dist[0] = 0;
        while (true) {
            int i = -1;
            for (int j = 0; j < m; j++) if (!seen[j] && dist[j] < Double.POSITIVE_INFINITY && (i < 0 || dist[j] < dist[i])) i = j;
            if (i < 0) return null;
            if (i == 1) break;
            seen[i] = true;
            for (int j = 1; j < m; j++) {
                double d = dist[i] + Math.hypot(nodes.get(j).x() - nodes.get(i).x(), nodes.get(j).y() - nodes.get(i).y());
                if (!seen[j] && d < dist[j] && free(nodes.get(i), nodes.get(j), walls, r)) { dist[j] = d; prev[j] = i; }
            }
        }
        List<XY> out = new ArrayList<>();
        for (int i = prev[1]; i > 0; i = prev[i]) out.add(0, nodes.get(i));
        return out;
    }

    /** Is there a clear line to a tag? The wall the tag hangs on doesn't count. */
    static boolean sees(double x, double y, double tx, double ty, Field f) {
        XY a = new XY(x, y), b = new XY(tx, ty);
        for (Shape z : f.shapes()) if (z.kind().equals("wall") && !inside(z, b, 0.3) && crosses(z, a, b, 0)) return false;
        return true;
    }

    private static boolean inside(Shape z, XY p, double m) { return Math.abs(p.x() - z.x()) < z.w() / 2 + m && Math.abs(p.y() - z.y()) < z.h() / 2 + m; }
    private static boolean free(XY a, XY b, List<Shape> walls, double r) {
        for (Shape z : walls) if (crosses(z, a, b, inside(z, a, r) || inside(z, b, r) ? 0.05 : r - 0.005)) return false;
        return true;
    }
    private static boolean crosses(Shape z, XY a, XY b, double m) {
        double t0 = 0, t1 = 1;
        double[][] axes = {{a.x(), b.x() - a.x(), z.x() - z.w() / 2 - m, z.x() + z.w() / 2 + m}, {a.y(), b.y() - a.y(), z.y() - z.h() / 2 - m, z.y() + z.h() / 2 + m}};
        for (double[] q : axes) {
            if (Math.abs(q[1]) < 1e-9) { if (q[0] <= q[2] || q[0] >= q[3]) return false; continue; }
            double u = (q[2] - q[0]) / q[1], v = (q[3] - q[0]) / q[1];
            t0 = Math.max(t0, Math.min(u, v));
            t1 = Math.min(t1, Math.max(u, v));
            if (t0 >= t1) return false;
        }
        return true;
    }
}
