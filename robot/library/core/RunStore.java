package stealthyplot.core;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.function.BiConsumer;
import java.util.function.Supplier;
import java.util.stream.Stream;

/** Keeps the last few recorded autos, on disk too, so they survive a restart. All the slow work is on its own thread. */
public final class RunStore {
    public static final int KEEP = 8;
    /** list describes every kept run, newest first. */
    public interface Listener { void changed(String list, String key, String json, String dropped); }

    private final Path folder;
    private final Listener listener;
    private final BiConsumer<String, Exception> trouble;
    private final LinkedHashMap<String, Map<String, Object>> kept = new LinkedHashMap<>();
    private long count;
    private final ExecutorService work = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "StealthyPlot recordings");
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY);
        return t;
    });

    /** folder may be null, to keep nothing on disk. */
    public RunStore(Path folder, Listener listener, BiConsumer<String, Exception> trouble) {
        this.folder = folder;
        this.listener = listener;
        this.trouble = trouble;
        if (folder != null) work.execute(this::load);
    }

    @SuppressWarnings("unchecked")
    private void load() {
        if (!Files.isDirectory(folder)) return;
        List<Path> files = new ArrayList<>();
        try (Stream<Path> all = Files.list(folder)) { all.filter(f -> f.getFileName().toString().matches("run-\\d{8}\\.json")).sorted().forEach(files::add); }
        catch (IOException e) { trouble.accept("could not read its recordings", e); return; }
        int old = Math.max(0, files.size() - KEEP);
        if (!files.isEmpty()) count = Long.parseLong(key(files.get(files.size() - 1)));
        for (Path f : files.subList(0, old)) try { Files.deleteIfExists(f); } catch (IOException e) { trouble.accept("could not remove an old recording", e); }
        for (Path f : files.subList(old, files.size())) {
            try {
                String text = Files.readString(f);
                keep(key(f), (Map<String, Object>) Json.parse(text), text);
            } catch (IOException | RuntimeException e) {
                // One cut off by the power going out must not hide the others.
                trouble.accept("skipped the recording " + f.getFileName(), e);
            }
        }
    }
    private static String key(Path f) { String n = f.getFileName().toString(); return n.substring(4, n.length() - 5); }

    /** Saves one run. make is called on the other thread. */
    public void add(Supplier<Map<String, Object>> make) {
        work.execute(() -> {
            try {
                // Counted, not named after the time: a robot's clock is often wrong until the Driver Station connects.
                String key = String.format("%08d", ++count);
                Map<String, Object> run = make.get();
                String text = Json.write(run);
                if (folder != null) {
                    Files.createDirectories(folder);
                    Path part = folder.resolve("run-" + key + ".part");
                    Files.writeString(part, text);
                    Files.move(part, folder.resolve("run-" + key + ".json"), java.nio.file.StandardCopyOption.REPLACE_EXISTING);
                }
                keep(key, run, text);
            } catch (IOException | RuntimeException e) { trouble.accept("could not save a recording", e); }
        });
    }

    private void keep(String key, Map<String, Object> run, String text) {
        Map<String, Object> about = new LinkedHashMap<>();
        about.put("key", key);
        for (String k : new String[] {"name", "when", "match", "red", "time"}) about.put(k, run.get(k));
        kept.put(key, about);
        String dropped = null;
        if (kept.size() > KEEP) {
            dropped = kept.keySet().iterator().next();
            kept.remove(dropped);
            if (folder != null) try { Files.deleteIfExists(folder.resolve("run-" + dropped + ".json")); } catch (IOException e) { trouble.accept("could not remove an old recording", e); }
        }
        List<Object> list = new ArrayList<>(kept.values());
        java.util.Collections.reverse(list);
        listener.changed(Json.write(list), key, text, dropped);
    }

    /** Runs something after everything asked for so far. */
    public void after(Runnable r) { work.execute(r); }
}
