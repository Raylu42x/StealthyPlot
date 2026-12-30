package stealthyplot.core;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;

/** The project file from the planner. Matches web/src/core/types.ts. Blue-corner coordinates, meters, radians. */
public final class Model {
    private Model() {}

    public record XY(double x, double y) {}
    public record Pose(double x, double y, double h) {}
    /** Pose plus how fast and which way the robot is already going. */
    public record Start(double x, double y, double h, double speed, double dir) {}
    public record Shape(String kind, double x, double y, double w, double h, double speed) {}
    public record Field(double length, double width, boolean rotated, boolean centerOrigin, List<Shape> shapes) {}
    public record Robot(double mass, double moi, double length, double width, double wheelbase, double trackwidth,
        double wheelRadius, double gearing, double topSpeed, double stallTorque, double maxTorque, double grip, double effort) {}
    public record Tuning(double kPosition, double kHeading, double lead, double tolPosition, double tolHeading, double tagRange, double tagJump, double stuckTime, double tagWait) {}
    public record Tag(int id, double x, double y, double yaw) {}
    /** Where a camera sits on the robot, how wide it sees, and how far. */
    public record Camera(double x, double y, double yaw, double fov, double range) {}
    public record Action(String name, double seconds, List<Object> args) {}

    /** h, in, out and speed may be null. */
    public record Point(double x, double y, Double h, XY in, XY out, Double speed) {}
    public record Event(String action, double at, Double to, List<Object> args) {}
    public record Zone(double from, double to, Double maxSpeed, Double maxAccel, Double maxSpin) {}
    public record Aim(double x, double y, double offset) {}
    public record Check(String kind, String id, boolean not, double seconds, double spare, int tag, double x, double y, double w, double h) {}

    public sealed interface Step permits Drive, Act, Wait, Until, If, Repeat, Together, Call, Stop {}
    public record Drive(String name, List<Point> points, XY startOut, double endSpeed, Double maxSpeed, Double maxAccel, Aim aim,
        List<Event> events, List<Zone> zones, boolean reroute, double patience) implements Step {}
    public record Act(String action, boolean waits, Double timeout, List<Object> args) implements Step {}
    public record Wait(double seconds) implements Step {}
    public record Until(Check check, double timeout, double simSeconds) implements Step {}
    /** timed: what "enough time to finish" measures, when yes also carries what comes later. */
    public record If(Check check, List<Step> yes, List<Step> no, boolean sim, List<Step> timed) implements Step {}
    public record Repeat(int times, Check check, boolean sim, List<Step> steps) implements Step {}
    public record Together(List<List<Step>> lanes, boolean all) implements Step {}
    public record Call(String block) implements Step {}
    public record Stop() implements Step {}

    public record Auto(String id, String name, Pose start, List<Step> steps, boolean block) {}
    public record Project(double autoSeconds, Field field, Robot robot, Tuning tuning, Map<String, Action> actions, Map<String, String> conditions, List<Auto> autos, List<Tag> tags, List<Camera> cameras) {
        public Auto auto(String id) { for (Auto a : autos) if (a.id.equals(id)) return a; return null; }
    }

    // ---- reading ----
    /** One JSON object, with helpers that name the missing key when something is wrong. */
    private record Obj(Map<String, Object> m) {
        @SuppressWarnings("unchecked")
        static Obj of(Object o) {
            if (!(o instanceof Map)) throw new IllegalArgumentException("Expected an object in the project file but found " + o);
            return new Obj((Map<String, Object>) o);
        }
        double num(String k) { if (m.get(k) instanceof Double d) return d; throw new IllegalArgumentException("Missing number \"" + k + "\" in the project file"); }
        double num(String k, double d) { return m.get(k) instanceof Double v ? v : d; }
        Double maybe(String k) { return m.get(k) instanceof Double v ? v : null; }
        String str(String k) { return m.get(k) instanceof String v ? v : ""; }
        boolean flag(String k) { return Boolean.TRUE.equals(m.get(k)); }
        Obj obj(String k) { return m.get(k) == null ? null : of(m.get(k)); }
        XY xy(String k) { Obj o = obj(k); return o == null ? null : new XY(o.num("x"), o.num("y")); }
        List<Object> raw(String k) { return m.get(k) instanceof List<?> l ? new ArrayList<>(l) : null; }
        <T> List<T> list(String k, Function<Object, T> f) {
            List<T> out = new ArrayList<>();
            if (m.get(k) instanceof List<?> l) for (Object o : l) out.add(f.apply(o));
            return out;
        }
    }

    public static Project read(String json) {
        Obj p = Obj.of(Json.parse(json));
        if (p.num("version") != 1) throw new IllegalArgumentException("This project file is from a newer StealthyPlot. Send the project to the robot again.");
        Obj f = p.obj("field"), r = p.obj("robot"), t = p.obj("tuning");
        Field field = new Field(f.num("length"), f.num("width"), !"mirror".equals(f.str("symmetry")), "center".equals(f.str("origin")),
            f.list("shapes", o -> { Obj s = Obj.of(o); return new Shape(s.str("kind"), s.num("x"), s.num("y"), s.num("w"), s.num("h"), s.num("speed", 1.5)); }));
        Robot robot = new Robot(r.num("mass"), r.num("moi"), r.num("length"), r.num("width"), r.num("wheelbase"), r.num("trackwidth"),
            r.num("wheelRadius"), r.num("gearing"), r.num("topSpeed"), r.num("stallTorque"), r.num("maxTorque"), r.num("grip"), r.num("effort"));
        Tuning tuning = new Tuning(t.num("kPosition"), t.num("kHeading"), t.num("lead"), t.num("tolPosition"), t.num("tolHeading"), t.num("tagRange"), t.num("tagJump"), t.num("stuckTime", 0.5), t.num("tagWait", 0.8));
        Map<String, Action> actions = new HashMap<>();
        for (Obj a : p.list("actions", Obj::of)) actions.put(a.str("id"), new Action(a.str("name"), a.num("seconds", 0), a.raw("args")));
        Map<String, String> conditions = new HashMap<>();
        for (Obj c : p.list("conditions", Obj::of)) conditions.put(c.str("id"), c.str("name"));
        List<Auto> autos = p.list("autos", o -> {
            Obj a = Obj.of(o), s = a.obj("start");
            return new Auto(a.str("id"), a.str("name"), new Pose(s.num("x"), s.num("y"), s.num("h")), steps(a.m.getOrDefault("run", a.m.get("steps"))), a.flag("block"));
        });
        return new Project(p.num("autoSeconds"), field, robot, tuning, actions, conditions, autos,
            f.list("tags", o -> { Obj q = Obj.of(o); return new Tag((int) q.num("id"), q.num("x"), q.num("y"), q.num("yaw")); }),
            r.list("cameras", o -> { Obj q = Obj.of(o); return new Camera(q.num("x"), q.num("y"), q.num("yaw"), q.num("fov"), q.num("range")); }));
    }

    private static List<Step> steps(Object list) {
        List<Step> out = new ArrayList<>();
        if (list instanceof List<?> l) for (Object o : l) out.add(step(Obj.of(o)));
        return out;
    }

    private static Check check(Obj c) {
        if (c == null) return null;
        Obj r = c.obj("rect");
        return new Check(c.str("kind"), c.str("id"), c.flag("not"), c.num("seconds", 0), c.num("spare", 0), (int) c.num("tag", 0),
            r == null ? 0 : r.num("x"), r == null ? 0 : r.num("y"), r == null ? 0 : r.num("w"), r == null ? 0 : r.num("h"));
    }

    private static Step step(Obj s) {
        switch (s.str("type")) {
            case "drive": {
                Obj a = s.obj("aim");
                return new Drive(s.str("name"),
                    s.list("points", o -> { Obj q = Obj.of(o); return new Point(q.num("x"), q.num("y"), q.maybe("h"), q.xy("in"), q.xy("out"), q.maybe("speed")); }),
                    s.xy("startOut"), s.num("endSpeed", 0), s.maybe("maxSpeed"), s.maybe("maxAccel"),
                    a == null ? null : new Aim(a.num("x"), a.num("y"), a.num("offset", 0)),
                    s.list("events", o -> { Obj e = Obj.of(o); return new Event(e.str("action"), e.num("at"), e.maybe("to"), e.raw("args")); }),
                    s.list("zones", o -> { Obj z = Obj.of(o); return new Zone(z.num("from"), z.num("to"), z.maybe("maxSpeed"), z.maybe("maxAccel"), z.maybe("maxSpin")); }),
                    s.flag("reroute"), s.num("patience", 1));
            }
            case "action": return new Act(s.str("action"), s.flag("wait"), s.maybe("timeout"), s.raw("args"));
            case "wait": return new Wait(s.num("seconds"));
            case "until": return new Until(check(s.obj("check")), s.num("timeout"), s.num("simSeconds", 0));
            case "if": return new If(check(s.obj("check")), steps(s.m.get("yes")), steps(s.m.get("no")), s.flag("sim"), steps(s.m.getOrDefault("timed", s.m.get("yes"))));
            case "repeat": return new Repeat((int) s.num("times"), check(s.obj("check")), s.flag("sim"), steps(s.m.get("steps")));
            case "together": return new Together(s.list("lanes", Model::steps), !"first".equals(s.str("until")));
            case "call": return new Call(s.str("block"));
            case "stop": return new Stop();
            default: throw new IllegalArgumentException("Unknown step type \"" + s.str("type") + "\". Send the project to the robot again.");
        }
    }
}
