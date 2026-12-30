package stealthyplot.core;

import java.util.ArrayList;
import java.util.List;
import stealthyplot.core.Model.*;

/** Runs an auto. Knows nothing about WPILib, so it can be tested on a laptop. */
public final class Runner {
    /** What the auto needs from the robot. Everything is in blue-corner coordinates. */
    public interface Body {
        double now();
        Start where();
        void drive(double vx, double vy, double omega);
        /** held: it runs until it is cancelled, however long it says it takes. */
        Running start(String action, List<Object> args, boolean held);
        boolean check(String condition);
        /** tag 0 means any */
        boolean seesTag(int tag);
        /** Robot-relative acceleration in m/s² without gravity, or null if nothing measures it. */
        default double[] accel() { return null; }
        /** Robot-relative acceleration in m/s² that the motors' torque should be giving, or null if unknown. */
        default double[] push() { return null; }
        /** The newest AprilTag reading, believed or not, or null if there never was one. */
        default SlipWatch.Look look() { return null; }
        /** When a tag reading was last believed. */
        default double believed() { return Double.NEGATIVE_INFINITY; }
        default double volts() { return Double.NaN; }
        /** The robot is really here. Its heading was right. */
        default void correct(double x, double y) {}
    }
    public interface Running {
        /** Runs one loop. True once it has finished. */
        boolean tick();
        void cancel();
    }
    private abstract static class Node {
        /** True once finished. */
        abstract boolean tick();
        void cancel() {}
    }

    private final Project p;
    private final Body body;
    private final double began;
    private final Node root;
    private final SlipWatch watch;
    private SlipWatch.Finding slip;
    private final List<Running> background = new ArrayList<>();
    private boolean stopped, drove, finished;
    private int depth;
    public String status = "";
    /** What happened, for watching it again in the planner. */
    public final Recorder log;
    /** The drive that moved the robot in this loop, or null. */
    private Follower following;

    public Runner(Project p, Auto auto, Body body) {
        this.p = p;
        this.body = body;
        watch = new SlipWatch(p);
        began = body.now();
        log = new Recorder(began);
        root = new Sequence(auto.steps());
    }

    /** The drive that is moving the robot, or null between drives. */
    public Follower following() { return following; }
    public double timeElapsed() { return body.now() - began; }
    public double timeLeft() { return p.autoSeconds() - (body.now() - began); }

    /** Call every 20 ms. True once the auto is over. */
    public boolean tick() {
        if (finished) return true;
        drove = false;
        following = null;
        slip = watch.update(body.now(), body.where(), body.accel(), body.push(), body.look());
        boolean end = root.tick() || stopped;
        background.removeIf(Running::tick);
        if (!drove) body.drive(0, 0, 0);
        log.row(body.now(), body.where(), following, body.look(), body.believed(), body.volts());
        // Background actions get to finish, but an explicit Stop ends everything.
        if (end && (stopped || background.isEmpty())) { cancel(); return true; }
        return false;
    }

    public void cancel() {
        if (finished) return;
        finished = true;
        root.cancel();
        background.forEach(Running::cancel);
        background.clear();
        body.drive(0, 0, 0);
    }

    private boolean ask(Check c, List<Step> lane) {
        boolean r = switch (c.kind()) {
            case "condition" -> body.check(p.conditions().getOrDefault(c.id(), ""));
            case "timeLeft" -> timeLeft() > c.seconds();
            case "canFinish" -> estimate(lane, body.where()) + c.spare() <= timeLeft();
            case "tag" -> body.seesTag(c.tag());
            case "zone" -> { Start w = body.where(); yield Math.abs(w.x() - c.x()) <= c.w() / 2 && Math.abs(w.y() - c.y()) <= c.h() / 2; }
            default -> false;
        };
        return c.not() != r;
    }

    /** A decision, written down so the planner can show the same way through. */
    private boolean decide(Check c, List<Step> lane) {
        boolean r = ask(c, lane);
        log.mark(body.now(), "choice", "", r ? 1 : 0);
        return r;
    }

    private Node make(Step s) {
        if (s instanceof Drive d) return new Driving(d);
        if (s instanceof Act a) return new Acting(a);
        if (s instanceof Wait w) return new Waiting(null, w.seconds());
        if (s instanceof Until u) return new Waiting(u.check(), u.timeout());
        if (s instanceof If f) { boolean yes = decide(f.check(), f.timed()); return new Sequence(yes ? f.yes() : f.no()); }
        if (s instanceof Repeat r) return new Repeating(r);
        if (s instanceof Together t) return new Parallel(t);
        if (s instanceof Call c) { Auto b = p.auto(c.block()); return new Sequence(b == null ? List.of() : b.steps()); }
        stopped = true;
        return new Sequence(List.of());
    }

    private final class Sequence extends Node {
        private final List<Step> steps;
        private int i;
        private Node cur;
        Sequence(List<Step> steps) { this.steps = steps; }
        @Override boolean tick() {
            // A block that runs itself would never return.
            if (++depth > 60) { depth--; return true; }
            try {
                while (i < steps.size() && !stopped) {
                    if (cur == null) cur = make(steps.get(i));
                    if (stopped || !cur.tick()) return false;
                    cur = null;
                    i++;
                }
                return true;
            } finally { depth--; }
        }
        @Override void cancel() { if (cur != null) cur.cancel(); }
    }

    private final class Repeating extends Node {
        private final Repeat r;
        private int i;
        private Sequence cur;
        Repeating(Repeat r) { this.r = r; }
        @Override boolean tick() {
            while (true) {
                if (cur == null) {
                    if (i++ >= r.times() || (r.check() != null && !decide(r.check(), r.steps()))) return true;
                    cur = new Sequence(r.steps());
                }
                if (!cur.tick()) return false;
                cur = null;
            }
        }
        @Override void cancel() { if (cur != null) cur.cancel(); }
    }

    private final class Parallel extends Node {
        private final List<Node> lanes = new ArrayList<>();
        private final boolean all;
        Parallel(Together t) { all = t.all(); for (List<Step> l : t.lanes()) lanes.add(new Sequence(l)); }
        @Override boolean tick() {
            int before = lanes.size();
            lanes.removeIf(Node::tick);
            if (lanes.isEmpty()) return true;
            if (!all && lanes.size() < before) { cancel(); return true; }
            return false;
        }
        @Override void cancel() { lanes.forEach(Node::cancel); lanes.clear(); }
    }

    private final class Waiting extends Node {
        private final Check check;
        private final double end;
        private final int mark;
        Waiting(Check check, double seconds) { this.check = check; end = body.now() + seconds; status = check == null ? "Waiting" : "Waiting until"; mark = log.mark(body.now(), "wait", check == null ? "Wait" : "Wait until", seconds); }
        @Override boolean tick() {
            boolean over = body.now() >= end - 1e-6 || (check != null && ask(check, List.of()));
            if (over) log.mark(body.now(), "done", "", mark);
            return over;
        }
    }

    private Running launch(String id, List<Object> args, boolean held) {
        Action a = p.actions().get(id);
        if (a == null) return null;
        log.mark(body.now(), "start", a.name(), a.seconds());
        return body.start(a.name(), args != null ? args : a.args() != null ? a.args() : List.of(), held);
    }

    private final class Acting extends Node {
        private Running run;
        private final double end;
        private final int mark;
        Acting(Act a) {
            Action q = p.actions().get(a.action());
            status = q == null ? "" : q.name();
            mark = a.waits() ? log.mark(body.now(), "action", status, q == null ? 0 : q.seconds()) : -1;
            run = launch(a.action(), a.args(), false);
            end = a.timeout() == null ? Double.POSITIVE_INFINITY : body.now() + a.timeout();
            if (!a.waits() && run != null) { background.add(run); run = null; }
        }
        @Override boolean tick() {
            boolean over = run == null || run.tick();
            if (!over && body.now() < end) return false;
            if (!over) run.cancel();
            if (mark >= 0) log.mark(body.now(), "done", over ? "" : "ran out of time", mark);
            return true;
        }
        @Override void cancel() { if (run != null) run.cancel(); }
    }

    private final class Driving extends Node {
        private final Drive d;
        private final Follower f;
        private final boolean[] fired;
        private final Running[] held;
        private final int mark;
        Driving(Drive d) {
            this.d = d;
            status = d.name();
            f = new Follower(body.where(), d, p, body.now());
            mark = log.mark(body.now(), "drive", d.name(), f.plannedTime());
            fired = new boolean[d.events().size()];
            held = new Running[fired.length];
        }
        @Override boolean tick() {
            Start me = body.where();
            int before = f.detours;
            if (slip != null && !f.nearEnd()) {
                log.mark(body.now(), "slip", "", 0);
                if (slip.at() != null) {
                    body.correct(slip.at().x(), slip.at().y());
                    me = new Start(slip.at().x(), slip.at().y(), me.h(), 0, me.h());
                }
                f.dodge(body.now(), me);
            }
            slip = null;
            f.update(body.now(), me);
            if (f.detours > before) log.mark(body.now(), "around", "", 0);
            if (f.detours > 0) status = d.name() + " (going around something)";
            body.drive(f.vx, f.vy, f.omega);
            drove = true;
            following = f;
            if (f.done) log.mark(body.now(), "done", f.timedOut ? "ran out of time" : "", mark);
            for (int i = 0; i < fired.length; i++) {
                Event e = d.events().get(i);
                if (!fired[i] && (f.fraction >= e.at() - 1e-6 || (f.done && e.to() == null))) {
                    fired[i] = true;
                    Running r = launch(e.action(), e.args(), e.to() != null);
                    if (r != null) { if (e.to() == null) background.add(r); else held[i] = r; }
                }
                if (held[i] != null && (f.done || f.fraction >= e.to())) { held[i].cancel(); held[i] = null; }
                else if (held[i] != null && held[i].tick()) held[i] = null;
            }
            return f.done;
        }
        @Override void cancel() { for (Running r : held) if (r != null) r.cancel(); }
    }

    // ---- how long would these steps take from here? ----
    private static final class Clock { Start at; double t; boolean stop; }

    public double estimate(List<Step> steps, Start from) {
        Clock c = new Clock();
        c.at = from;
        walk(steps, c, 0);
        return c.t;
    }
    private static Start still(Start s) { return new Start(s.x(), s.y(), s.h(), 0, s.dir()); }

    private boolean guess(Check c, boolean sim, List<Step> lane, Clock k, int d) {
        boolean r;
        switch (c.kind()) {
            case "condition": return sim;
            case "timeLeft": r = timeLeft() - k.t > c.seconds(); break;
            case "canFinish": {
                Clock q = new Clock();
                q.at = k.at;
                walk(lane, q, d + 1);
                r = k.t + q.t + c.spare() <= timeLeft();
                break;
            }
            case "zone": r = Math.abs(k.at.x() - c.x()) <= c.w() / 2 && Math.abs(k.at.y() - c.y()) <= c.h() / 2; break;
            default: return sim;
        }
        return c.not() != r;
    }

    private void walk(List<Step> steps, Clock c, int d) {
        if (d > 12) return;
        for (Step s : steps) {
            if (c.stop || c.t > 120) return;
            if (s instanceof Drive q) {
                PathPlan tr = PathPlan.drive(c.at, q, p.robot(), p.field());
                PathPlan.Sample e = tr.at(tr.time);
                c.at = new Start(e.x(), e.y(), e.h(), tr.spin ? 0 : e.v(), e.dir());
                c.t += tr.time;
            } else if (s instanceof Act a) {
                Action q = p.actions().get(a.action());
                if (a.waits() && q != null) { c.t += Math.min(q.seconds(), a.timeout() == null ? Double.POSITIVE_INFINITY : a.timeout()); c.at = still(c.at); }
            } else if (s instanceof Wait w) { c.t += w.seconds(); c.at = still(c.at); }
            else if (s instanceof Until u) { c.t += Math.min(u.simSeconds(), u.timeout()); c.at = still(c.at); }
            else if (s instanceof If f) walk(guess(f.check(), f.sim(), f.timed(), c, d) ? f.yes() : f.no(), c, d + 1);
            else if (s instanceof Repeat r) {
                for (int i = 0; i < Math.min(r.times(), 30) && !c.stop; i++) {
                    if (r.check() != null && !guess(r.check(), r.sim(), r.steps(), c, d)) break;
                    walk(r.steps(), c, d + 1);
                }
            } else if (s instanceof Together t) {
                Clock pick = null;
                Start at = c.at;
                for (List<Step> l : t.lanes()) {
                    Clock q = new Clock();
                    q.at = c.at;
                    q.t = c.t;
                    walk(l, q, d + 1);
                    if (q.at != c.at) at = q.at;
                    if (pick == null || (t.all() ? q.t > pick.t : q.t < pick.t)) pick = q;
                }
                if (pick != null) c.t = pick.t;
                c.at = still(at);
            } else if (s instanceof Call q) { Auto b = p.auto(q.block()); if (b != null) walk(b.steps(), c, d + 1); }
            else if (s instanceof Stop) c.stop = true;
        }
    }
}
