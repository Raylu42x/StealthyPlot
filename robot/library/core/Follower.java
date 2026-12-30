package stealthyplot.core;

import java.util.ArrayList;
import java.util.List;
import stealthyplot.core.Model.*;

/**
 * Drives one path by position. Each loop it finds where the robot is along the path, takes the
 * planned speed for that spot, and steers back to the line. Being late never makes it cut corners,
 * and a hard bump makes it plan again from where it landed. If something is in the way and won't
 * move, it backs off and goes around.
 */
public final class Follower {
    private static final double REPLAN_DISTANCE = 0.6, MAX_CORRECTION = 1.5;
    /** Guess for something it can't see: about a robot wide. Forgotten after a while, since robots move. */
    private static final double OBSTACLE = 0.9, REMEMBER = 5, BACK_OFF = 0.3;
    private static final int MAX_DETOURS = 2;
    /** Extra seconds for getting back after a hard push, and for finishing when it is nearly there. */
    private static final double EXTRA = 5, NEARLY = 2;

    private record Obstacle(Shape shape, double seen) {}

    private final Drive drive;
    private final Project p;
    private final double t0;
    /** When to give up, and the longest that being pushed around may stretch it. */
    private double limit, longest;
    private PathPlan plan;
    private List<Point> left;
    private double planStart, baseFraction;
    private int at;
    private double replanAt;
    private final List<Obstacle> obstacles = new ArrayList<>();
    private double markX, markY, markAt, wanted, lastUpdate, heading, remaining = Double.POSITIVE_INFINITY;

    /** Field-relative m/s and rad/s. */
    public double vx, vy, omega;
    /** The spot on the line it is steering to right now, and the heading it should have. */
    public double toX, toY, toH;
    /** Share of the drive that is done, 0 to 1. */
    public double fraction;
    public boolean done, timedOut;
    /** How many times it went around something. */
    public int detours;

    public Follower(Start start, Drive drive, Project p, double now) {
        this.drive = drive;
        this.p = p;
        t0 = lastUpdate = now;
        left = drive.points();
        build(start, drive.startOut(), now);
        mark(start, now);
        limit = plan.time + drive.patience();
        longest = limit + EXTRA;
    }

    public double plannedTime() { return plan.time; }

    private Drive with(List<Point> pts, XY out, List<Zone> zones) {
        return new Drive(drive.name(), pts, out, drive.endSpeed(), drive.maxSpeed(), drive.maxAccel(), drive.aim(), drive.events(), zones, drive.reroute(), drive.patience());
    }

    private void build(Start s, XY out, double now) {
        Field world = world(now);
        plan(s, out, now);
        if (drive.reroute() && !left.isEmpty() && Walls.hits(plan, p.robot(), world, 0.05)) {
            Point first = left.get(0);
            List<XY> via = Walls.around(s.x(), s.y(), first.x(), first.y(), p.robot(), world);
            if (via != null && !via.isEmpty()) {
                List<Point> pts = new ArrayList<>();
                for (XY q : via) pts.add(new Point(q.x(), q.y(), null, null, null, null));
                pts.add(new Point(first.x(), first.y(), first.h(), null, first.out(), first.speed()));
                pts.addAll(left.subList(1, left.size()));
                left = pts;
                plan(s, null, now);
            }
        }
    }

    private void plan(Start s, XY out, double now) {
        List<Zone> zones = new ArrayList<>();
        double span = 1 - baseFraction;
        for (Zone z : drive.zones()) if (z.to() > baseFraction && span > 1e-6) zones.add(new Zone((z.from() - baseFraction) / span, (z.to() - baseFraction) / span, z.maxSpeed(), z.maxAccel(), z.maxSpin()));
        plan = PathPlan.drive(s, with(left, out, zones), p.robot(), p.field());
        planStart = now;
        at = 0;
    }

    /** The field plus whatever it recently ran into. */
    private Field world(double now) {
        Field f = p.field();
        obstacles.removeIf(o -> now - o.seen() > REMEMBER);
        if (obstacles.isEmpty()) return f;
        List<Shape> all = new ArrayList<>(f.shapes());
        for (Obstacle o : obstacles) all.add(o.shape());
        return new Field(f.length(), f.width(), f.rotated(), f.centerOrigin(), all);
    }

    /** Drops the points already behind the robot, and the curve handle that no longer fits. */
    private void trim() {
        baseFraction = fraction;
        int seg = 0;
        while (seg < plan.anchors.length - 2 && plan.anchors[seg + 1] <= at) seg++;
        left = new ArrayList<>(left.subList(seg, left.size()));
        Point f = left.get(0);
        left.set(0, new Point(f.x(), f.y(), f.h(), null, f.out(), f.speed()));
    }

    private void mark(Start me, double now) { markX = me.x(); markY = me.y(); markAt = now; wanted = 0; }

    /** True once it has been told to drive for a while and has hardly moved. */
    private boolean stuck(double now, Start me, double speed) {
        wanted += speed * Math.min(0.1, now - lastUpdate);
        double moved = Math.hypot(me.x() - markX, me.y() - markY);
        if (speed < 0.1 || moved > 0.12) { mark(me, now); return false; }
        if (now - markAt < p.tuning().stuckTime()) return false;
        boolean yes = moved < Math.max(0.02, 0.25 * wanted);
        mark(me, now);
        return yes;
    }

    private static boolean inside(Shape z, double x, double y, double m) { return Math.abs(x - z.x()) < z.w() / 2 + m && Math.abs(y - z.y()) < z.h() / 2 + m; }

    /** Assumes something robot-sized is right in front, backs off, and heads around it. False when there is no way. */
    private boolean goAround(Start me, double dir, double now) {
        if (detours >= MAX_DETOURS) return false;
        Robot r = p.robot();
        double c = Math.cos(dir), s = Math.sin(dir), turn = dir - me.h();
        double reach = r.length() / 2 * Math.abs(Math.cos(turn)) + r.width() / 2 * Math.abs(Math.sin(turn)) + OBSTACLE / 2 + 0.02;
        Shape box = new Shape("wall", me.x() + c * reach, me.y() + s * reach, OBSTACLE, OBSTACLE, 0);
        double body = Math.min(r.length(), r.width()) / 2;
        List<Point> old = left;
        double oldBase = baseFraction;
        PathPlan oldPlan = plan;
        int oldAt = at;
        trim();
        // Points it is sitting on can't be reached. The last one matters too much to skip.
        while (left.size() > 1 && inside(box, left.get(0).x(), left.get(0).y(), body)) left.remove(0);
        obstacles.add(new Obstacle(box, now));
        Field world = world(now);
        double bx = me.x() - c * BACK_OFF, by = me.y() - s * BACK_OFF;
        boolean room = bx > body && by > body && bx < world.length() - body && by < world.width() - body;
        for (Shape z : p.field().shapes()) if (z.kind().equals("wall") && Walls.depth(bx, by, me.h(), r, z) > 0) room = false;
        if (!room) { bx = me.x(); by = me.y(); }
        Point first = left.get(0);
        List<XY> via = inside(box, first.x(), first.y(), body) ? null : Walls.around(bx, by, first.x(), first.y(), r, world);
        if (via == null) { left = old; baseFraction = oldBase; plan = oldPlan; at = oldAt; obstacles.remove(obstacles.size() - 1); return false; }
        List<Point> pts = new ArrayList<>();
        if (room) pts.add(new Point(bx, by, null, null, null, 0.6));
        for (XY q : via) pts.add(new Point(q.x(), q.y(), null, null, null, null));
        pts.addAll(left);
        left = pts;
        detours++;
        plan(new Start(me.x(), me.y(), me.h(), 0, me.h()), null, now);
        limit = now - t0 + plan.time + drive.patience();
        longest = Math.max(longest, limit);
        return true;
    }

    /** Near the end, touching something is often the point: a wall, a feeder, a scoring spot. */
    public boolean nearEnd() { return plan.spin || remaining <= 0.5; }

    /** Told that it is stuck on something in front of it, at {@code me}. Goes around if it may, or plans again from here. */
    public void dodge(double now, Start me) {
        if (drive.reroute() && goAround(me, heading, now)) return;
        replan(now, me);
    }
    private void replan(double now, Start me) {
        trim();
        build(me, null, now);
        limit = Math.max(limit, Math.min(longest, now - t0 + plan.time + drive.patience()));
    }

    public void update(double now, Start me) {
        Tuning k = p.tuning();
        boolean stops = drive.endSpeed() <= 0;
        // Still well on its way: a moment more beats starting the next step while rolling.
        boolean moving = me.speed() > 0.5 && now - t0 < limit + NEARLY;
        if (now - t0 > limit && !moving) { done = timedOut = true; vx = vy = omega = 0; return; }

        double along = 0, cx = plan.x[0], cy = plan.y[0], tPath;
        if (plan.spin) tPath = now - planStart;
        else {
            // Closest spot on the path, only looking ahead so crossings don't confuse it.
            double best = Double.POSITIVE_INFINITY;
            int end = at;
            while (end < plan.n - 1 && plan.s[end] - plan.s[at] < 0.8) end++;
            int from = at;
            double u = 0;
            for (int i = from; i < Math.max(end, from + 1) && i < plan.n - 1; i++) {
                double dx = plan.x[i + 1] - plan.x[i], dy = plan.y[i + 1] - plan.y[i], l2 = dx * dx + dy * dy;
                double q = l2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((me.x() - plan.x[i]) * dx + (me.y() - plan.y[i]) * dy) / l2));
                double px = plan.x[i] + dx * q, py = plan.y[i] + dy * q, d = Math.hypot(me.x() - px, me.y() - py);
                if (d < best - 1e-9) { best = d; at = i; u = q; cx = px; cy = py; }
            }
            if (best > REPLAN_DISTANCE && now > replanAt) {
                replanAt = now + 0.5;
                replan(now, me);
                update(now, me);
                return;
            }
            along = plan.s[at] + (plan.s[at + 1] - plan.s[at]) * u;
            tPath = plan.t[at] + (plan.t[at + 1] - plan.t[at]) * u;
        }
        fraction = baseFraction + (1 - baseFraction) * (plan.spin ? Math.min(1, tPath / Math.max(plan.time, 1e-6)) : along / plan.length);

        // The lead covers drivetrain delay, and is also what gets the robot moving from a stop.
        PathPlan.Sample r = plan.at(tPath + Math.max(k.lead(), 0.02));
        int last = plan.n - 1;
        boolean ending = tPath + Math.max(k.lead(), 0.02) >= plan.time;
        if (ending && stops) { cx = plan.x[last]; cy = plan.y[last]; }
        toX = cx; toY = cy; toH = r.h();
        double ex = (cx - me.x()) * k.kPosition(), ey = (cy - me.y()) * k.kPosition(), m = Math.hypot(ex, ey);
        if (m > MAX_CORRECTION) { ex *= MAX_CORRECTION / m; ey *= MAX_CORRECTION / m; }
        vx = Math.cos(r.dir()) * r.v() + ex;
        vy = Math.sin(r.dir()) * r.v() + ey;
        heading = r.dir();
        remaining = plan.length - along;
        if (!nearEnd() && drive.reroute() && k.stuckTime() > 0 && stuck(now, me, r.v()) && goAround(me, r.dir(), now)) {
            lastUpdate = now;
            update(now, me);
            return;
        }
        lastUpdate = now;
        double spinMax = PathPlan.top(p.robot()) / PathPlan.lever(p.robot());
        omega = Math.max(-spinMax, Math.min(spinMax, r.w() + k.kHeading() * PathPlan.wrap(r.h() - me.h())));

        if (stops) {
            boolean there = Math.hypot(plan.x[last] - me.x(), plan.y[last] - me.y()) < k.tolPosition() && Math.abs(PathPlan.wrap(plan.h[last] - me.h())) < k.tolHeading();
            // Being on the last spot isn't enough: a loop starts there too.
            done = there && me.speed() < 0.25 && (ending || (!plan.spin && plan.length - along < 0.1));
        } else done = plan.spin ? ending : along >= plan.length - 0.03;
        if (done) fraction = 1;
        if (done && stops) vx = vy = omega = 0;
    }
}
