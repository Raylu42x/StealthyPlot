import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import stealthyplot.core.*;
import stealthyplot.core.Model.*;

/** How much work the library does. Run robot/test.sh bench. */
public class Bench {
    static double slowest, sum;
    static int loops;
    static void auto(Project p, boolean print, String when) {
        Auto a = p.autos().get(0);
        double[] s = {a.start().x(), a.start().y(), a.start().h(), 0, 0, 0, 0};
        Runner.Body b = new Runner.Body() {
            public double now() { return s[6]; }
            public Start where() { double v = Math.hypot(s[3], s[4]); return new Start(s[0], s[1], s[2], v, Math.atan2(s[4], s[3])); }
            public void drive(double x, double y, double w) { s[3] = x; s[4] = y; s[5] = w; }
            public boolean check(String c) { return true; }
            public boolean seesTag(int t) { return true; }
            public Runner.Running start(String n, List<Object> v, boolean held) { double end = s[6] + 0.5; return new Runner.Running() { public boolean tick() { return s[6] > end; } public void cancel() {} }; }
        };
        Runner r = new Runner(p, a, b);
        slowest = sum = loops = 0;
        long mem = memory();
        while (true) {
            long t = System.nanoTime();
            boolean end = r.tick();
            double ms = (System.nanoTime() - t) / 1e6;
            slowest = Math.max(slowest, ms); sum += ms; loops++;
            if (end) break;
            for (int i = 0; i < 3; i++) s[i] += s[i + 3] * 0.02;
            s[6] += 0.02;
        }
        if (print) System.out.printf("%-34s slowest loop %7.3f ms   average %7.4f ms   %4.0f KB made over %d loops%n", when, slowest, sum / loops, (memory() - mem) / 1024.0, loops);
    }
    static long memory() { return ((com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean()).getThreadAllocatedBytes(Thread.currentThread().getId()); }
    public static void main(String[] a) throws Exception {
        String g = Files.readString(Path.of(a[0]));
        long t = System.nanoTime();
        Project p = Model.read(g.substring(g.indexOf("{", 1), g.indexOf(",\"cases\":")));
        System.out.printf("reading the project                %.0f ms%n", (System.nanoTime() - t) / 1e6);
        auto(p, true, "first auto, nothing rehearsed");
        t = System.nanoTime();
        Rehearsal.run(p, 5, () -> false);
        System.out.printf("5 rehearsals                       %.0f ms%n", (System.nanoTime() - t) / 1e6);
        auto(p, true, "after rehearsing");
        for (int i = 0; i < 200; i++) auto(p, false, "");
        auto(p, true, "fully warm");
    }
}
