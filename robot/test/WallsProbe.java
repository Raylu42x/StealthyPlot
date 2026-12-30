import stealthyplot.core.Model.*;

/** Bumper-to-wall overlap, worked out separately from the library by sampling points. */
class WallsProbe {
    static double depth(double x, double y, double h, Robot r, Shape z) {
        double worst = 0, c = Math.cos(h), s = Math.sin(h);
        for (int i = 0; i <= 16; i++) for (int j = 0; j <= 16; j++) {
            double a = (i / 16.0 - 0.5) * r.length(), b = (j / 16.0 - 0.5) * r.width(), px = x + a * c - b * s, py = y + a * s + b * c;
            worst = Math.max(worst, Math.min(z.w() / 2 - Math.abs(px - z.x()), z.h() / 2 - Math.abs(py - z.y())));
        }
        return worst;
    }
}
