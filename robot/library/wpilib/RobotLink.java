package stealthyplot;

import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;
import stealthyplot.core.Json;
import stealthyplot.core.RunStore;

/**
 * Tells the planner what the robot is doing, over NetworkTables. It only sends. Nothing here lets the
 * planner move the robot. The names and order must match web/src/link.ts.
 */
final class RobotLink {
    private final NetworkTable table;
    private final DoubleArrayPublisher live;
    private final IntegerArrayPublisher tags;
    private final StringPublisher project, list, measured, tests;
    /** The last result of each measuring test, by its name. Only the store's thread touches it. */
    private final Map<String, Object> results = new LinkedHashMap<>();
    private final Map<String, StringPublisher> runs = new HashMap<>();
    private final Path folder;
    private final RunStore store;

    /** projectText is the autos file the robot is using, so the planner can tell if it has changed since. */
    RobotLink(NetworkTable table, String projectText) {
        this.table = table;
        live = table.getDoubleArrayTopic("live").publish();
        tags = table.getIntegerArrayTopic("tagsNow").publish();
        project = table.getStringTopic("project").publish();
        list = table.getStringTopic("runList").publish();
        measured = table.getStringTopic("measured").publish();
        tests = table.getStringTopic("measureTests").publish();
        project.set(String.valueOf(projectText.replace("\r", "").hashCode()));
        list.set("[]");
        // A simulated robot must not leave files in the project.
        folder = RobotBase.isReal() ? Filesystem.getOperatingDirectory().toPath().resolve("stealthyplot") : null;
        store = new RunStore(folder, this::kept, RobotLink::trouble);
        store.after(() -> {
            try {
                if (folder == null || !Files.exists(folder.resolve("measured.json"))) return;
                if (Json.parse(Files.readString(folder.resolve("measured.json"))) instanceof Map<?, ?> m) m.forEach((k, v) -> results.put(String.valueOf(k), v));
                measured.set(Json.write(results));
            } catch (IOException | RuntimeException e) { trouble("could not read its measurements", e); }
        });
    }
    private static void trouble(String what, Exception e) { DriverStation.reportWarning("StealthyPlot " + what + ": " + e, false); }

    /** The planner asks for one recording at a time, so the big ones only travel when someone looks. */
    private void kept(String all, String key, String json, String dropped) {
        StringPublisher p = table.getStringTopic("runs/" + key).publish();
        p.set(json);
        runs.put(key, p);
        StringPublisher old = dropped == null ? null : runs.remove(dropped);
        if (old != null) old.close();
        list.set(all);
    }

    void live(double[] values, long[] seen) { live.set(values); tags.set(seen); }
    void run(Supplier<Map<String, Object>> make) { store.add(make); }
    void tests(String about) { tests.set(about); }
    /** Keeps the other tests' results, so they can be done one at a time, on different days. */
    void measured(String test, Map<String, Object> result) {
        store.after(() -> {
            results.put(test, result);
            String text = Json.write(results);
            measured.set(text);
            if (folder == null) return;
            try { Files.createDirectories(folder); Files.writeString(folder.resolve("measured.json"), text); }
            catch (IOException e) { trouble("could not save its measurements", e); }
        });
    }
}
