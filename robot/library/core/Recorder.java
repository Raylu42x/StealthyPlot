package stealthyplot.core;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import stealthyplot.core.Model.*;

/** Writes down what one auto did, small enough to send over the radio. The planner draws it over the plan. */
public final class Recorder {
    private static final double EVERY = 0.04;
    private static final int MOST = 1500;
    private static final String[] COLUMNS = {"t", "x", "y", "h", "v", "toX", "toY", "toH", "tagX", "tagY", "tagOk"};

    private final double began;
    private final List<double[]> rows = new ArrayList<>();
    private final List<Object> marks = new ArrayList<>();
    private double next, seen, last, volts = Double.NaN;

    public Recorder(double now) { began = seen = last = now; }

    /** Call every loop. on is the drive being followed, or null. look is the newest tag reading and believed when one was last used. */
    public void row(double now, Start me, Follower on, SlipWatch.Look look, double believed, double battery) {
        last = now;
        // Not Math.min, which would stay NaN forever.
        if (battery < volts || Double.isNaN(volts)) volts = battery;
        if (now - began < next - 1e-6 || rows.size() >= MOST) return;
        next = now - began + EVERY;
        double none = Double.NaN;
        boolean tag = look != null && look.time() > seen;
        if (tag) seen = look.time();
        rows.add(new double[] {now - began, me.x(), me.y(), me.h(), me.speed(),
            on == null ? none : on.toX, on == null ? none : on.toY, on == null ? none : on.toH,
            tag ? look.x() : none, tag ? look.y() : none, !tag ? none : believed >= look.time() - 1e-6 ? 1 : 0});
    }

    /**
     * kind: drive, action and wait begin a step, and done ends the one whose number is its value. start, choice,
     * slip and around happen along the way. Returns this mark's number.
     */
    public int mark(double now, String kind, String text, double value) {
        if (marks.size() >= MOST) return -1;
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("t", now - began);
        m.put("kind", kind);
        m.put("text", text);
        m.put("value", value);
        marks.add(m);
        return marks.size() - 1;
    }

    public double seconds() { return last - began; }

    /** Everything so far, ready for {@link Json#write}. Call it once the auto is over. */
    public Map<String, Object> result() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("time", seconds());
        m.put("volts", volts);
        m.put("marks", marks);
        for (int i = 0; i < COLUMNS.length; i++) {
            List<Object> c = new ArrayList<>(rows.size());
            for (double[] r : rows) c.add(r[i]);
            m.put(COLUMNS[i], c);
        }
        return m;
    }
}
