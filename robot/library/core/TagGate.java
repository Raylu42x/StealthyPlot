package stealthyplot.core;

import stealthyplot.core.Model.*;

/** Decides which AprilTag readings to believe, and how much. */
public final class TagGate {
    private double offX, offY, wasX, wasY, lastAt = Double.NEGATIVE_INFINITY, firstAt;
    private int agreeing;

    /**
     * Like {@link #trust}, but when a camera keeps insisting on the same far-off spot and nothing disagrees,
     * it is believed. Otherwise a robot that slipped more than the biggest allowed jump could never recover.
     */
    public double judge(Project p, double x, double y, Start me, int tags, double distance, double ambiguity, double spin, boolean moving, double now) {
        double t = trust(p, x, y, me, tags, distance, ambiguity, spin, moving);
        if (!Double.isNaN(t)) { agreeing = 0; return t; }
        t = trust(p, x, y, me, tags, distance, ambiguity, spin, false);
        if (Double.isNaN(t)) return t;
        double dx = x - me.x(), dy = y - me.y();
        // Steady compared to where the robot thinks it is, or simply steady: it may be stuck with its wheels spinning.
        if (agreeing == 0 || now - lastAt > 0.3 || Math.min(Math.hypot(dx - offX, dy - offY), Math.hypot(x - wasX, y - wasY)) > 0.3) { agreeing = 0; firstAt = now; }
        agreeing++;
        offX = dx; offY = dy; wasX = x; wasY = y; lastAt = now;
        return agreeing >= 6 && now - firstAt >= 0.25 ? t : Double.NaN;
    }

    /**
     * Returns how far off the reading might be in meters (smaller = trusted more), or NaN to ignore it.
     * moving is false while disabled, when a big jump is just the robot being set down.
     */
    public static double trust(Project p, double x, double y, Start me, int tags, double distance, double ambiguity, double spin, boolean moving) {
        Tuning t = p.tuning();
        if (tags < 1 || !Double.isFinite(x) || !Double.isFinite(y) || (x == 0 && y == 0)) return Double.NaN;
        if (x < -0.3 || y < -0.3 || x > p.field().length() + 0.3 || y > p.field().width() + 0.3) return Double.NaN;
        if (distance > t.tagRange() || Math.abs(spin) > 6) return Double.NaN;
        if (tags == 1) {
            if (ambiguity > 0.4) return Double.NaN;
            if (moving && Math.hypot(x - me.x(), y - me.y()) > t.tagJump()) return Double.NaN;
        }
        return Math.max(0.03, 0.04 * (1 + distance * distance) / (tags * tags));
    }
}
