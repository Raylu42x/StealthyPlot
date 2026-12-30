import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Random;
import stealthyplot.core.*;
import stealthyplot.core.Model.*;

/** Laptop tests for the robot library. Run robot/test.sh. */
public class CoreTest {
    static int fails;
    static void check(boolean ok, String what) { System.out.println((ok ? "ok    " : "FAIL  ") + what); if (!ok) fails++; }

    /** A swerve robot that reacts late, with drifting odometry and noisy tag readings. */
    static class Sim implements Runner.Body {
        final Project p;
        final Random rnd = new Random(4);
        double t, x, y, h, vx, vy, w, cx, cy, cw;   // truth and command
        double ex, ey, eh;                          // estimate
        double lag = 0.08, drift = 0.03;
        boolean tags = true, hasFuel = true;
        double worst;
        /** Things that are really there but that the library is never told about. */
        List<Shape> hidden = new ArrayList<>();
        /** Wheels spinning against something, so odometry thinks it is moving. */
        boolean slips;
        final TagGate gate = new TagGate();
        double pushing;
        /** The gyro's acceleration, on or off, and the wheels' own speed while they slip. */
        boolean gyro;
        double ux, uy, ax, ay, px, py, corrected = Double.NaN;
        SlipWatch.Look saw;
        List<String> log = new ArrayList<>();
        Map<String, Double> takes = Map.of("Shoot", 1.6, "Intake", 99.0, "Spin up shooter", 0.6);

        Sim(Project p, Pose s) { this.p = p; x = ex = s.x(); y = ey = s.y(); h = eh = s.h(); }
        public double now() { return t; }
        public Start where() { if (slips) return new Start(ex, ey, eh, Math.hypot(ux, uy) < 0.1 ? 0 : Math.hypot(ux, uy), Math.atan2(uy, ux)); return new Start(ex, ey, eh, Math.hypot(vx, vy) < 0.1 ? 0 : Math.hypot(vx, vy), Math.atan2(vy, vx)); }
        final Forces forces = new Forces();
        /** Driven around before, so the gyro has already shown it can be believed. */
        void proven() { for (int i = 1; i < 20; i++) forces.update(i * 0.02 - 1, new double[] {6, 0}, new double[] {6, 0}); }
        /** Turned this far on the robot without anyone telling the code. */
        double mounted;
        public double[] accel() { return forces.felt(); }
        public double[] push() { return forces.push(); }
        double[] gyroNow() {
            // Shaking, a slight tilt, and a sensor that tops out at 2 g
            double c = Math.cos(h + mounted), s = Math.sin(h + mounted), fx = ax * c + ay * s + 0.4 + rnd.nextGaussian() * 4, fy = -ax * s + ay * c - 0.3 + rnd.nextGaussian() * 4;
            return new double[] {Math.max(-19.6, Math.min(19.6, fx)), Math.max(-19.6, Math.min(19.6, fy))};
        }
        double[] torqueNow() {
            double c = Math.cos(h), s = Math.sin(h);
            return new double[] {px * c + py * s + rnd.nextGaussian(), -px * s + py * c + rnd.nextGaussian()};
        }
        double used = Double.NEGATIVE_INFINITY;
        public SlipWatch.Look look() { return saw; }
        public double believed() { return used; }
        public void correct(double a, double b) { corrected = Math.hypot(a - x, b - y); ex = a; ey = b; }
        public void drive(double a, double b, double c) { cx = a; cy = b; cw = c; }
        public boolean check(String c) { return hasFuel; }
        public boolean seesTag(int id) { return tags; }
        public Runner.Running start(String name, List<Object> args, boolean held) {
            log.add(String.format("%.1f start %s%s", t, name, args.isEmpty() ? "" : args));
            double end = t + takes.getOrDefault(name, 0.5);
            return new Runner.Running() {
                public boolean tick() { return t >= end; }
                public void cancel() { log.add(String.format("%.1f cancel %s", t, name)); }
            };
        }
        void step(double dt) {
            // First-order lag plus the real grip limit
            double k = 1 - Math.exp(-dt / lag), ax = (cx - vx) * k, ay = (cy - vy) * k, m = Math.hypot(ax, ay), cap = 1.1 * 9.81 * dt;
            if (m > cap) { ax *= cap / m; ay *= cap / m; }
            double bx = vx, by = vy;
            if (slips) {
                // The wheels turn as told. The robot only follows as well as the carpet grips.
                ux += (cx - ux) * k; uy += (cy - uy) * k;
                double q = Math.hypot(ux - vx, uy - vy), g = q > cap ? cap / q : 1;
                ax = (ux - vx) * g; ay = (uy - vy) * g;
            }
            px = ax / dt; py = ay / dt;
            vx += ax; vy += ay; w += (cw - w) * k;
            double ox = x, oy = y, wx = slips ? ux : vx, wy = slips ? uy : vy;
            h += w * dt;
            x += vx * dt; if (blocked()) { x = ox; vx = 0; }
            y += vy * dt; if (blocked()) { y = oy; vy = 0; }
            this.ax = (vx - bx) / dt; this.ay = (vy - by) / dt;
            if ((x == ox || y == oy) && Math.hypot(cx, cy) > 0.3 && (Math.abs(cx) > Math.abs(cy) ? x == ox : y == oy)) pushing += dt;
            ex += (slips ? wx : vx) * dt * (1 + drift); ey += (slips ? wy : vy) * dt * (1 - drift); eh += w * dt;
            if (tags && rnd.nextInt(3) == 0) {
                double mx = x + rnd.nextGaussian() * 0.02, my = y + rnd.nextGaussian() * 0.02;
                saw = new SlipWatch.Look(t, mx, my);
                if (!Double.isNaN(gate.judge(p, mx, my, where(), 1, 2, 0, w, true, t))) { used = t; ex += (mx - ex) * 0.15; ey += (my - ey) * 0.15; }
            }
            t += dt;
            if (gyro) forces.update(t, gyroNow(), torqueNow());
        }
        boolean blocked() { for (Shape z : hidden) if (WallsProbe.depth(x, y, h, p.robot(), z) > 0.001) return true; return false; }
    }
    static Shape box(double x, double y, double w, double h) { return new Shape("wall", x, y, w, h, 0); }
    static Auto auto(List<Step> steps, Pose s) { return new Auto("t", "t", s, steps, false); }
    static double run(Sim s, Runner r, double max, java.util.function.Consumer<Sim> each) {
        while (s.t < max && !r.tick()) { each.accept(s); s.step(0.02); }
        return s.t;
    }
    static Drive drive(List<Point> pts, List<Event> ev, double endSpeed, boolean reroute) { return new Drive("d", pts, null, endSpeed, null, null, null, ev, List.of(), reroute, 1.5); }
    static Point pt(double x, double y, Double h) { return new Point(x, y, h, null, null, null); }

    @SuppressWarnings("unchecked")
    public static void main(String[] a) throws Exception {
        Map<String, Object> g = (Map<String, Object>) Json.parse(Files.readString(Path.of(a[0])));
        String projectText = Files.readString(Path.of(a[0]));
        // The project is the first value in the golden file; read it through the same reader the robot uses.
        int from = projectText.indexOf("{", 1), to = projectText.indexOf(",\"cases\":");
        Project p = Model.read(projectText.substring(from, to));

        // 1. Same paths as the web planner
        double off = 0;
        for (Object o : (List<Object>) g.get("cases")) {
            Map<String, Object> c = (Map<String, Object>) o, s = (Map<String, Object>) c.get("start");
            Project one = Model.read(projectText.substring(from, to).replaceFirst("\"autos\":\\[.*$", "\"autos\":[{\"id\":\"q\",\"name\":\"q\",\"start\":{\"x\":0,\"y\":0,\"h\":0},\"steps\":[" + write(c.get("drive")) + "]}]}"));
            PathPlan pl = PathPlan.drive(new Start(n(s, "x"), n(s, "y"), n(s, "h"), n(s, "speed"), n(s, "dir")), (Drive) one.autos().get(0).steps().get(0), p.robot(), p.field());
            off = Math.max(off, Math.abs(pl.time - n(c, "time")));
            for (int i = 0; i < 9; i++) {
                int j = (int) Math.round(i / 8.0 * (pl.n - 1));
                off = Math.max(off, Math.abs(pl.x[j] - ((List<Double>) c.get("x")).get(i)) + Math.abs(pl.y[j] - ((List<Double>) c.get("y")).get(i)) + Math.abs(pl.h[j] - ((List<Double>) c.get("h")).get(i)) + Math.abs(pl.v[j] - ((List<Double>) c.get("v")).get(i)));
            }
        }
        check(off < 1e-6, "40 paths match the web planner (largest difference " + off + ")");

        // 2. The sample auto, start to finish, with lag, drift and noise
        Auto sample = p.autos().get(0);
        for (boolean fuel : new boolean[] {true, false}) {
            Sim s = new Sim(p, sample.start());
            s.hasFuel = fuel;
            Runner r = new Runner(p, sample, s);
            double[] deep = {0};
            double t = run(s, r, 25, q -> { for (Shape z : p.field().shapes()) if (z.kind().equals("wall")) deep[0] = Math.max(deep[0], WallsProbe.depth(q.x, q.y, q.h, p.robot(), z)); });
            System.out.printf("      sample auto, fuel=%s: %.2f s (planned %.2f with fuel), deepest wall contact %.3f m%n      %s%n", fuel, t, n(g, "sampleTime"), deep[0], s.log);
            check(t < 20, "sample auto finishes in time");
            check(deep[0] < 0.03, "and stays off the walls");
            if (!fuel) check(s.log.stream().filter(q -> q.contains("start Shoot")).count() == 2 && Math.abs(t - n(g, "otherTime")) < 1, "with no fuel it goes deeper, rejoins, and shoots again");
            check(Math.hypot(s.x - 2.6, s.y - 2.3) < 0.08, String.format("and ends on the shooting spot (%.3f m off)", Math.hypot(s.x - 2.6, s.y - 2.3)));
        }

        // 2b. Three drives in a row run into each other without stopping
        for (boolean shove : new boolean[] {false, true}) {
            Auto j = p.autos().get(1);
            Sim s = new Sim(p, j.start());
            Runner r = new Runner(p, j, s);
            double[] slow = {9, 9, 9};
            boolean[] hit = {false};
            double t = run(s, r, 12, q -> {
                if (shove && !hit[0] && q.t > 0.5) { hit[0] = true; q.y += 0.4; q.ey += 0.4; }
                if (q.t > 0.4) slow[0] = Math.min(slow[0], Math.hypot(q.x - 10.5, q.y - 6) > 1 ? Math.hypot(q.vx, q.vy) : 9);
                slow[1] = Math.min(slow[1], Math.hypot(q.x - 7.8, q.y - 2.5));
                slow[2] = Math.min(slow[2], Math.hypot(q.x - 8.6, q.y - 4.6));
            });
            check(slow[0] > 1 && Math.hypot(s.x - 10.5, s.y - 6) < 0.08 && Math.abs(t - n(g, "joinedTime")) < (shove ? 1 : 0.5) && Math.max(slow[1], slow[2]) < (shove ? 0.3 : 0.12),
                String.format("joined drives%s never drop below %.1f m/s, %.2f s (planned %.2f), pass the points %.2f and %.2f m away", shove ? " after a shove" : "", slow[0], t, n(g, "joinedTime"), slow[1], slow[2]));
        }

        // 3. Shoved a meter sideways halfway
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(8, 5, 1.57), pt(10, 6.5, 0.0)), List.of(), 0, true)), st), s);
            boolean[] hit = {false};
            double t = run(s, r, 10, q -> { if (!hit[0] && q.t > 0.8) { hit[0] = true; q.x += 1; q.ex += 1; } });
            check(Math.hypot(s.x - 10, s.y - 6.5) < 0.08 && t < 4, String.format("recovers from a 1 m shove (%.3f m off after %.2f s)", Math.hypot(s.x - 10, s.y - 6.5), t));
        }
        // 3b. A loop that comes back to where it began has to be driven, not skipped
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(8, 3, 0.0), pt(7, 4.5, 0.0), pt(6.5, 2, 0.0)), List.of(), 0, true)), st), s);
            double[] far = {0};
            double t = run(s, r, 10, q -> far[0] = Math.max(far[0], q.y));
            check(far[0] > 4.3 && t > 2 && Math.hypot(s.x - 6.5, s.y - 2) < 0.08, String.format("drives a loop back to its start (%.2f s)", t));
        }
        // 3c. Shoved for a while: it gets there before the next step begins
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(10, 2, 0.0)), List.of(), 0, true)), st), s);
            double t = run(s, r, 15, q -> { if (q.t > 0.6 && q.t < 1.4) { q.y += 0.04; q.ey += 0.04; } });
            check(Math.hypot(s.x - 10, s.y - 2) < 0.08, String.format("finishes the drive after a long shove (%.3f m off, %.2f s)", Math.hypot(s.x - 10, s.y - 2), t));
        }
        // 4. Starts somewhere unexpected, with the hub in the way
        {
            Pose st = new Pose(3.2, 4.0, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(7, 4, 0.0)), List.of(), 0, true)), st), s);
            double[] deep = {0};
            double t = run(s, r, 10, q -> { for (Shape z : p.field().shapes()) if (z.kind().equals("wall")) deep[0] = Math.max(deep[0], WallsProbe.depth(q.x, q.y, q.h, p.robot(), z)); });
            check(Math.hypot(s.x - 7, s.y - 4) < 0.08 && deep[0] < 0.03, String.format("finds its own way around the hub (%.2f s, contact %.3f m)", t, deep[0]));
        }
        // 5. Blocked: gives up instead of pushing forever
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(10, 2, 0.0)), List.of(), 0, true)), st), s);
            double t = run(s, r, 15, q -> { if (q.x > 7.5) { q.x = 7.5; q.ex = 7.5; q.vx = 0; } });
            check(t < 8, String.format("a drive with no way through gives up after %.2f s", t));
        }
        // 5b. Something parked in the way that nobody told it about
        Object[][] cases = {
            {"a parked robot", List.of(box(9.5, 2, 0.8, 0.8)), 6.5, 2.0, 12.0, 2.0, false},
            {"a parked robot while the wheels slip", List.of(box(9.5, 2, 0.8, 0.8)), 6.5, 2.0, 12.0, 2.0, true},
            {"a robot half in the way", List.of(box(9.5, 2.6, 0.8, 0.8)), 6.5, 2.0, 12.0, 2.0, false},
            {"a robot on a diagonal", List.of(box(8.5, 4, 0.8, 0.8)), 6.8, 1.6, 10.2, 6.4, false},
            {"a robot by the wall", List.of(box(9.5, 0.9, 0.8, 0.8)), 6.5, 0.6, 12.0, 0.6, false},
            {"two robots side by side", List.of(box(9.5, 2, 0.8, 0.8), box(9.5, 2.85, 0.8, 0.8)), 6.5, 2.0, 12.0, 2.0, false},
            {"a robot already touching at the start", List.of(box(7.35, 2, 0.8, 0.8)), 6.5, 2.0, 10.0, 2.0, false},
        };
        for (Object[] q : cases) {
            Pose st = new Pose((double) q[2], (double) q[3], 0);
            Sim s = new Sim(p, st);
            s.hidden = (List<Shape>) q[1];
            s.slips = (boolean) q[6];
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt((double) q[4], (double) q[5], 0.0)), List.of(), 0, true)), st), s);
            double[] deep = {0};
            double t = run(s, r, 20, z -> { for (Shape w : p.field().shapes()) if (w.kind().equals("wall")) deep[0] = Math.max(deep[0], WallsProbe.depth(z.x, z.y, z.h, p.robot(), w)); });
            double miss = Math.hypot(s.x - (double) q[4], s.y - (double) q[5]);
            check(miss < 0.1 && deep[0] < 0.05, String.format("gets around %s (%.2f m off, %.2f s, pushed for %.2f s)", q[0], miss, t, s.pushing));
        }
        // 5b2. The same, with spinning wheels and no tag to give it away. Only the gyro can tell.
        for (Object[] q : cases) {
            Pose st = new Pose((double) q[2], (double) q[3], 0);
            Sim s = new Sim(p, st);
            s.hidden = (List<Shape>) q[1];
            s.slips = s.gyro = true; s.tags = false;
            s.proven();
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt((double) q[4], (double) q[5], 0.0)), List.of(), 0, true)), st), s);
            double t = run(s, r, 20, z -> {});
            double miss = Math.hypot(s.x - (double) q[4], s.y - (double) q[5]);
            // Sliding along an edge costs accuracy until the next tag, so this only asks that it got past.
            check(miss < 1.5 && s.x > (double) q[2] + 2.5, String.format("no tags, wheels spinning: gets around %s (%.2f m off, %.2f s, knew where it was to %.2f m)", q[0], miss, t, s.corrected));
        }
        // 5b3. Neither tags nor gyro help in time: a tag that should be in view is missing
        {
            Pose st = new Pose(12, 6.9, Math.PI);
            for (boolean stuck : new boolean[] {true, false}) for (boolean gyro : new boolean[] {false, true}) {
                Sim s = new Sim(p, st);
                s.slips = true; s.tags = false; s.saw = new SlipWatch.Look(0, 0, 0); s.gyro = gyro;
                if (gyro) s.proven();
                if (stuck) s.hidden = List.of(box(10.7, 6.9, 0.8, 0.8));
                Runner r = new Runner(p, auto(List.of(new Drive("slow", List.of(pt(5, 6.9, Math.PI)), null, 0, 2.0, null, null, List.of(), List.of(), true, 1.5)), st), s);
                boolean[] around = {false};
                double t = run(s, r, 20, z -> around[0] |= r.status.contains("around"));
                System.out.printf("      tag missing, blocked=%s gyro=%s: went around=%s, ended %.2f m off after %.2f s%n", stuck, gyro, around[0], Math.hypot(s.x - 5, s.y - 6.9), t);
                check(stuck ? around[0] : !gyro || !around[0], stuck ? "a missing tag or the gyro gives it away" : "a blocked camera alone doesn't fool the gyro");
            }
        }
        // 5b4. Ordinary driving with a shaky gyro is never mistaken for slipping
        {
            int wrong = 0;
            for (int seed = 0; seed < 60; seed++) {
                Sim s = new Sim(p, sample.start());
                s.rnd.setSeed(seed);
                s.gyro = true; s.slips = seed % 2 == 0; s.tags = seed % 3 > 0;
                Runner r = new Runner(p, sample, s);
                run(s, r, 25, z -> {});
                if (!Double.isNaN(s.corrected)) wrong++;
            }
            check(wrong == 0, wrong + " false alarms in 60 autos with a shaky, tilted gyro");
            for (double turned : new double[] {Math.PI / 2, Math.PI, -Math.PI / 2}) {
                Sim s = new Sim(p, sample.start());
                s.gyro = true; s.mounted = turned;
                Runner r = new Runner(p, sample, s);
                boolean[] believed = {false};
                run(s, r, 25, z -> believed[0] |= s.forces.trusted());
                check(Double.isNaN(s.corrected) && !believed[0], "a gyro mounted " + Math.round(Math.toDegrees(turned)) + " degrees off is ignored");
            }
        }
        // 5c. Things that must not look like being stuck
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(new Drive("slow", List.of(pt(8, 2, 0.0)), null, 0, 0.15, null, null, List.of(), List.of(), true, 5)), st), s);
            boolean[] around = {false};
            run(s, r, 20, z -> around[0] |= r.status.contains("around"));
            check(!around[0] && Math.abs(s.x - 8) < 0.08, "creeping at 0.15 m/s is not stuck");
            Sim s2 = new Sim(p, st);
            s2.hidden = List.of(box(8.7, 2, 0.4, 2));
            Runner r2 = new Runner(p, auto(List.of(drive(List.of(pt(8.2, 2, 0.0)), List.of(), 0, true)), st), s2);
            around[0] = false;
            double t = run(s2, r2, 20, z -> around[0] |= r2.status.contains("around"));
            check(!around[0] && t < 5, String.format("driving up against a wall at the end is not stuck (%.2f s)", t));
        }
        // 6. Decisions about time
        {
            Pose st = new Pose(6.5, 2, 0);
            Check can = new Check("canFinish", "", false, 0, 0.5, 0, 0, 0, 0, 0);
            List<Step> far = List.of(drive(List.of(pt(10, 2, 0.0)), List.of(), 0, true));
            String shoot = p.actions().entrySet().stream().filter(e -> e.getValue().name().equals("Shoot")).findFirst().get().getKey();
            for (double wait : new double[] {5, 19}) {
                Sim s = new Sim(p, st);
                Runner r = new Runner(p, auto(List.of(new Wait(wait), new If(can, far, List.of(new Act(shoot, true, 0.4, null)), true, far)), st), s);
                run(s, r, 25, q -> {});
                check((s.x > 9.8) == (wait < 10), "after " + (int) wait + " s, 'enough time?' picks " + (s.x > 9.8 ? "the drive" : "the quick option"));
            }
        }
        // 7. Moving handoff: two drives joined without stopping
        {
            Pose st = new Pose(6.5, 2, 0);
            Sim s = new Sim(p, st);
            double[] slow = {9};
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(8.5, 2, 0.0)), List.of(), 2.5, false), drive(List.of(pt(10.5, 2, 0.0)), List.of(), 0, false)), st), s);
            double t = run(s, r, 10, q -> { if (q.x > 7.5 && q.x < 9.4) slow[0] = Math.min(slow[0], q.vx); });
            check(slow[0] > 1.9 && Math.abs(s.x - 10.5) < 0.08, String.format("joins two drives at speed (slowest %.2f m/s, %.2f s)", slow[0], t));
        }
        // 8. Background and side-by-side
        {
            Pose st = new Pose(6.5, 2, 0);
            String in = p.actions().entrySet().stream().filter(e -> e.getValue().name().equals("Intake")).findFirst().get().getKey();
            Sim s = new Sim(p, st);
            Runner r = new Runner(p, auto(List.of(drive(List.of(pt(9, 2, 0.0)), List.of(new Event(in, 0.2, 0.7, null)), 0, false), new Together(List.of(List.of(new Act(in, true, null, null)), List.of(new Wait(0.5))), false)), st), s);
            double t = run(s, r, 10, q -> {});
            check(s.log.size() == 4 && t < 4, "held and raced actions start and stop once: " + s.log);
        }
        // 8b. Rehearsing runs every auto without a robot
        Rehearsal.run(p, 1, () -> false);
        check(true, "rehearsal runs every auto");
        // 9. Tag readings
        {
            Start me = new Start(4, 4, 0, 1, 0);
            check(Double.isNaN(TagGate.trust(p, 6, 4, me, 1, 2, 0.1, 0, true)), "ignores a 2 m jump from a single tag");
            check(!Double.isNaN(TagGate.trust(p, 6, 4, me, 2, 2, 0, 0, true)), "believes the same jump from two tags");
            TagGate gate = new TagGate();
            int first = -1;
            for (int i = 0; i < 20 && first < 0; i++) if (!Double.isNaN(gate.judge(p, 6 + 0.02 * (i % 3), 4, me, 1, 2, 0.1, 0, true, i * 0.05))) first = i;
            check(first >= 5 && first <= 8, "believes a far-off camera once it insists (reading " + first + ")");
            TagGate mixed = new TagGate();
            boolean fooled = false;
            for (int i = 0; i < 40; i++) { fooled |= !Double.isNaN(mixed.judge(p, 6, 4, me, 1, 2, 0.1, 0, true, i * 0.05)); mixed.judge(p, 4.05, 4, me, 1, 2, 0.1, 0, true, i * 0.05 + 0.01); }
            check(!fooled, "but not while another camera disagrees");
            check(Double.isNaN(TagGate.trust(p, -2, 4, me, 3, 2, 0, 0, true)), "ignores readings off the field");
        }
        long t0 = System.nanoTime();
        Drive d = drive(List.of(pt(3, 3, 2.0), pt(5, 1, -2.0), pt(7, 4, 0.0)), List.of(), 0, false);
        for (int i = 0; i < 2000; i++) PathPlan.drive(new Start(1, 1, 0, 0, 0), d, p.robot(), p.field());
        System.out.printf("      planning takes %.3f ms on this laptop%n", (System.nanoTime() - t0) / 2e9);
        // Recording
        {
            Sim m = new Sim(p, p.autos().get(0).start());
            Runner r = new Runner(p, p.autos().get(0), m);
            run(m, r, 25, z -> {});
            Map<String, Object> q = (Map<String, Object>) Json.parse(Json.write(r.log.result()));
            List<Double> xs = (List<Double>) q.get("x"), ts = (List<Double>) q.get("t"), tox = (List<Double>) q.get("toX"), ok = (List<Double>) q.get("tagOk");
            List<Map<String, Object>> marks = (List<Map<String, Object>>) q.get("marks");
            List<String> kinds = marks.stream().map(z -> z.get("kind") + ":" + z.get("text")).toList();
            double far = 0;
            for (int i = 0; i < xs.size(); i++) if (tox.get(i) != null) far = Math.max(far, Math.abs(xs.get(i) - tox.get(i)));
            check(xs.size() > 200 && Math.abs(ts.get(ts.size() - 1) - m.t) < 0.1 && far < 0.6, "records the whole auto (" + xs.size() + " rows, " + Json.write(r.log.result()).length() / 1000 + " kB)");
            check(kinds.containsAll(List.of("drive:To shooting spot", "action:Shoot", "choice:", "drive:Back to shoot", "start:Intake", "done:")), "and what it did " + kinds);
            long begins = marks.stream().filter(z -> List.of("drive", "action", "wait").contains(z.get("kind"))).count(), ends = marks.stream().filter(z -> "done".equals(z.get("kind"))).count();
            check(begins == ends, "every step that began also ended");
            check(ok.stream().anyMatch(z -> z != null && z == 1), "and when tags were used");
            check(Json.write(Json.parse("{\"a\":[1,-0.25,null,true],\"b\\\"\\n\":{}}")).equals("{\"a\":[1,-0.25,null,true],\"b\\\"\\u000a\":{}}"), "writes what it reads");
            Path dir = Files.createTempDirectory("runs");
            List<String> got = java.util.Collections.synchronizedList(new ArrayList<>());
            RunStore store = new RunStore(dir, (list, key, json, dropped) -> got.add(list), (why, e) -> got.add("trouble " + why));
            for (int i = 0; i < 11; i++) store.add(r.log::result);
            var done = new java.util.concurrent.CountDownLatch(1);
            store.after(done::countDown);
            done.await();
            Files.writeString(dir.resolve("run-00000012.json"), "{\"cut\":");
            List<String> again = java.util.Collections.synchronizedList(new ArrayList<>());
            var loaded = new java.util.concurrent.CountDownLatch(1);
            new RunStore(dir, (list, key, json, dropped) -> again.add(list), (why, e) -> again.add("trouble")).after(loaded::countDown);
            loaded.await();
            check(got.size() == 11 && ((List<Object>) Json.parse(got.get(10))).size() == RunStore.KEEP, "keeps the last " + RunStore.KEEP + " recordings");
            check(again.contains("trouble") && again.get(again.size() - 2).equals(got.get(10).replaceAll(",\\{\"key\":\"00000004\"[^}]*}", "")), "still there after a restart, and a broken file hides nothing else");
        }

        // Measuring
        Robot bot = p.robot();
        double asks = 1.1 * 9.81 * 0.85;
        for (double[] c : new double[][] {{0.97, 0.05, 4.3, 7.5, 0, 3}, {1.03, 0.03, 5.0, 9.5, 0, 2.2}, {1, 0.06, 4.6, 12, 7, 3}, {1, 0.05, 4.4, 9, 0, 6}}) {
            // wheel size, delay, top speed, acceleration from the motors, the carpet's grip if it slips, and the space
            double real = c[4] > 0 ? c[4] : c[3], space = c[5];
            System.out.println("      measuring in a " + space + " m square, needs " + java.util.Arrays.stream(Measure.Test.values()).map(z -> z.needs(bot)).toList());
            for (Measure.Test test : Measure.Test.values()) {
                MeasureSim q = new MeasureSim(test, bot, space, c);
                q.go();
                Map<String, Object> z = q.m.result();
                check(q.m.failed == null, q.m.status + " " + Math.round(q.t * 10) / 10.0 + " s, " + Math.round(q.far * 100) + " cm");
                if (q.m.failed != null) continue;
                double room = test == Measure.Test.WHEELS || test == Measure.Test.SPIN ? 0.05 : space - bot.length() - 0.15;
                check(q.far < room, "  stays in its space");
                switch (test) {
                    case DELAY -> check(Math.abs(n(z, "lag") - c[1] - 0.03) < 0.015, "  delay " + z.get("lag") + ", really about " + (c[1] + 0.03));
                    case WHEELS -> check(Math.abs(n(z, "wheels") - c[0]) < 0.005, "  wheel size " + z.get("wheels") + ", really " + c[0]);
                    case SPIN -> {
                        check(Math.abs(n(z, "top") * c[0] - c[2]) < 0.05 * c[2], "  top speed " + z.get("top") + " by its wheels, really " + c[2] / c[0] + ", reached " + z.get("reached"));
                        check(Math.abs(n(z, "spinUp") - q.spinMax) < 0.1 * q.spinMax, "  turning " + z.get("spinUp") + ", really " + q.spinMax);
                    }
                    case RUN -> {
                        double k = c[4] > 0 ? 1 : c[0], stops = Math.min(real, asks);
                        check(Math.abs(n(z, "accel") * k - real) < 0.12 * real, "  acceleration " + z.get("accel") + ", really " + real);
                        check(Math.abs(n(z, "brake") * k - stops) < 0.12 * stops, "  stopping " + z.get("brake") + ", really " + stops + " when asked for " + z.get("ask"));
                        check(z.containsKey("top") == space > 5, "  top speed only with a long run");
                    }
                }
            }
        }
        {
            MeasureSim q = new MeasureSim(Measure.Test.DELAY, bot, 3, new double[] {1, 0.05, 0.001, 0.001, 0});
            q.go();
            check(q.m.failed != null && q.m.result().isEmpty(), "gives up when the robot can't move: " + q.m.failed);
            q = new MeasureSim(Measure.Test.RUN, bot, 3, new double[] {1, 0.08, 4.6, 12, 3.5});
            q.go();
            check(q.far < 3 - bot.length(), "even on a slippery floor it stays in the square (" + Math.round(q.far * 100) + " of " + Math.round((3 - bot.length()) * 100) + " cm)");
            q = new MeasureSim(Measure.Test.RUN, bot, 2, new double[] {1, 0.05, 4.4, 9, 0});
            q.go();
            check(q.m.failed != null && q.far == 0, q.m.status);
        }
        // Overshooting: the floor is more slippery and the robot later than the planner thinks, then both are measured
        for (double grip : new double[] {0.8, 0.6, 0.45}) for (double late : new double[] {0.05, 0.08, 0.12}) {
            double before = overshoot(p, grip, late, 1.1, 0.06), after = overshoot(p, grip, late, grip, late);
            check(after < 0.06 && before > after, String.format("overshoot with grip %.2f and %.2f s delay: %.0f cm guessed, %.0f cm measured", grip, late, before * 100, after * 100));
        }
        System.out.println(fails == 0 ? "ALL PASSED" : fails + " FAILED");
        System.exit(fails == 0 ? 0 : 1);
    }
    static double n(Map<String, Object> m, String k) { return (Double) m.get(k); }
    static String write(Object o) {
        if (o instanceof Map<?, ?> m) { StringBuilder b = new StringBuilder("{"); m.forEach((k, v) -> b.append(b.length() > 1 ? "," : "").append('"').append(k).append("\":").append(write(v))); return b + "}"; }
        if (o instanceof List<?> l) { StringBuilder b = new StringBuilder("["); for (Object v : l) b.append(b.length() > 1 ? "," : "").append(write(v)); return b + "]"; }
        return o instanceof String s ? "\"" + s + "\"" : String.valueOf(o);
    }

    /** How far past its end a 4 m drive slides in meters, on a floor with this grip and a robot this late, when planned with other numbers. */
    static double overshoot(Project p, double grip, double late, double planGrip, double lead) {
        Robot r = p.robot(), plan = new Robot(r.mass(), r.moi(), r.length(), r.width(), r.wheelbase(), r.trackwidth(), r.wheelRadius(), r.gearing(), r.topSpeed(), r.stallTorque(), r.maxTorque(), planGrip, r.effort());
        Tuning k = p.tuning();
        Project q = new Project(p.autoSeconds(), new Field(50, 20, true, false, List.of()), plan, new Tuning(k.kPosition(), k.kHeading(), lead, k.tolPosition(), k.tolHeading(), k.tagRange(), k.tagJump(), 0, k.tagWait()), p.actions(), p.conditions(), p.autos(), p.tags(), p.cameras());
        Follower f = new Follower(new Start(10, 10, 0, 0, 0), new Drive("", List.of(new Point(14, 10, 0.0, null, null, null)), null, 0, null, null, null, List.of(), List.of(), false, 1), q, 0);
        java.util.ArrayDeque<double[]> told = new java.util.ArrayDeque<>();
        double x = 10, v = 0, cmd = 0, far = 0, dt = 0.001;
        for (int i = 0; i < 6000; i++) {
            double t = i * dt;
            if (i % 20 == 0 && !f.done) { f.update(t, new Start(x, 10, 0, Math.abs(v), v < 0 ? Math.PI : 0)); told.add(new double[] {t + 0.02, f.vx}); }
            while (!told.isEmpty() && told.peek()[0] <= t) cmd = told.poll()[1];
            v += Math.max(-grip * 9.81, Math.min(grip * 9.81, (cmd - v) / (late - 0.02))) * dt;
            x += v * dt;
            far = Math.max(far, x - 14);
        }
        return far;
    }

    /** A robot whose real numbers differ from the planner's. */
    static class MeasureSim {
        final Robot r;
        final double[] c;
        final Measure m;
        final java.util.ArrayDeque<double[]> late = new java.util.ArrayDeque<>();
        final Random rnd = new Random(2);
        double t, v, w, wheel, h = 0.4, x, far, accel, spinMax = 25;
        MeasureSim(Measure.Test test, Robot r, double space, double[] c) { this.r = r; this.c = c; m = new Measure(test, r, space, 0, h); }
        void go() {
            double lever = Math.hypot(r.wheelbase(), r.trackwidth()) / 2, dt = 0.001, before = h;
            int loop = 0;
            for (int i = 0; t < 60; i++) {
                // Loops come unevenly, and the newest position is up to 4 ms old.
                if (i % 4 == 0) before = h;
                if (i == loop) {
                    loop += 14 + rnd.nextInt(13);
                    // Wheels report their speed as if they were the size the code thinks.
                    if (m.update(t, before + rnd.nextGaussian() * 0.0005, wheel / c[0] + rnd.nextGaussian() * 0.01, w / c[0] + rnd.nextGaussian() * 0.01, c[4] > 0 ? accel + rnd.nextGaussian() : Double.NaN, 11.8)) return;
                    late.add(new double[] {t + c[1] - 0.01, m.v, m.omega});
                }
                double[] now = {0, 0, 0};
                while (late.size() > 1) { double[] a = late.poll(); if (late.peek()[0] > t) { late.addFirst(a); break; } }
                if (!late.isEmpty() && late.peek()[0] <= t) now = late.peek();
                double free = Math.max(0, 1 - Math.abs(wheel) / c[2]), most = Math.min(c[3], c[3] / 0.33 * free);
                double want = (now[1] * c[0] - wheel) / 0.03, push = want * wheel < 0 ? Math.max(-c[3], Math.min(c[3], want)) : Math.max(-most, Math.min(most, want));
                wheel += push * dt;
                double grip = c[4] > 0 ? c[4] : 99;
                accel = Math.max(-grip, Math.min(grip, (wheel - v) / 0.01));
                if (c[4] <= 0) { accel = push; v = wheel; } else v += accel * dt;
                w += Math.max(-spinMax, Math.min(spinMax, (Math.max(-c[2] / lever, Math.min(c[2] / lever, now[2] * c[0])) - w) / 0.03)) * Math.min(1, c[3]) * dt;
                h += w * dt;
                x += v * dt;
                far = Math.max(far, Math.abs(x));
                t += dt;
            }
        }
    }
}
