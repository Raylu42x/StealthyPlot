package stealthyplot.core;

/**
 * Checks the gyro against the motors before anything relies on it. A gyro that is mounted sideways or
 * unplugged would otherwise look like a robot that is always stuck. It is believed once it has agreed
 * with the motors' push for a moment of hard driving, in teleop or in auto.
 */
public final class Forces {
    private double fx, fy, px, py, last = Double.NaN, score;
    private boolean ok;
    private double[] felt, push;

    /** Call every loop with robot-relative m/s², or null when a sensor isn't answering. */
    public void update(double now, double[] felt, double[] push) {
        double dt = now - last;
        last = now;
        boolean good = usable(felt) && usable(push);
        this.felt = good ? felt : null;
        this.push = good ? push : null;
        if (!good || !(dt > 0 && dt < 0.2)) return;
        double k = 1 - Math.exp(-dt / 0.1);
        fx += (felt[0] - fx) * k; fy += (felt[1] - fy) * k;
        px += (push[0] - px) * k; py += (push[1] - py) * k;
        double m = Math.hypot(px, py);
        if (m < 4) return;
        // Being stuck looks like disagreeing, so doubt builds up slower than trust.
        score = Math.max(-0.5, Math.min(2, score + (Math.hypot(fx - px, fy - py) < 0.5 * m ? dt : -0.4 * dt)));
        if (score >= 0.2) ok = true; else if (score <= 0) ok = false;
    }
    private static boolean usable(double[] a) { return a != null && Double.isFinite(a[0]) && Double.isFinite(a[1]); }

    public boolean trusted() { return ok; }
    public double[] felt() { return ok ? felt : null; }
    public double[] push() { return ok ? push : null; }
}
