package stealthyplot.core;

import java.util.List;
import java.util.function.BooleanSupplier;
import stealthyplot.core.Model.*;

/**
 * Runs every auto in its head while the robot is disabled. Java is slow the first few times it runs
 * something, so this gets that over with before the match. Nothing on the robot moves.
 */
public final class Rehearsal implements Runner.Body {
    private double t;
    private Start at;
    private double vx, vy, w;

    private Rehearsal(Pose s) { at = new Start(s.x(), s.y(), s.h(), 0, s.h()); }

    /** Stops early once {@code stop} is true. */
    public static void run(Project p, int rounds, BooleanSupplier stop) {
        for (int i = 0; i < rounds; i++) for (Auto a : p.autos()) {
            if (a.block()) continue;
            Rehearsal me = new Rehearsal(a.start());
            Runner r = new Runner(p, a, me);
            while (me.t < 60 && !r.tick()) {
                if (stop.getAsBoolean()) return;
                me.step();
            }
        }
    }
    private void step() {
        t += 0.02;
        double v = Math.hypot(vx, vy);
        at = new Start(at.x() + vx * 0.02, at.y() + vy * 0.02, at.h() + w * 0.02, v < 0.1 ? 0 : v, v < 0.1 ? at.h() : Math.atan2(vy, vx));
    }
    @Override public double now() { return t; }
    @Override public Start where() { return at; }
    @Override public void drive(double x, double y, double omega) { vx = x; vy = y; w = omega; }
    /** Alternates, so both sides of a decision get their turn. */
    @Override public boolean check(String name) { return ((int) (t * 50)) % 2 == 0; }
    @Override public boolean seesTag(int tag) { return true; }
    @Override public Runner.Running start(String action, List<Object> args, boolean held) {
        return new Runner.Running() {
            @Override public boolean tick() { return true; }
            @Override public void cancel() {}
        };
    }
}
