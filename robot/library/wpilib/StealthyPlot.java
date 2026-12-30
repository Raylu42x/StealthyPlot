package stealthyplot;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.DoubleTopic;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;
import stealthyplot.core.Follower;
import stealthyplot.core.Forces;
import stealthyplot.core.Inputs;
import stealthyplot.core.Json;
import stealthyplot.core.Measure;
import stealthyplot.core.Model;
import stealthyplot.core.PathPlan;
import stealthyplot.core.Rehearsal;
import stealthyplot.core.Runner;
import stealthyplot.core.SlipWatch;
import stealthyplot.core.TagGate;

/**
 * Runs autos made in the StealthyPlot planner.
 *
 * <p>Autos are drawn for the blue alliance. On red, everything is flipped here, so the rest of the
 * library only ever thinks in blue coordinates.
 */
public final class StealthyPlot {
    /** Takes a camera reading, for example {@code drivetrain::addVisionMeasurement}. */
    @FunctionalInterface
    public interface VisionSink { void add(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs); }

    private static final double NT_TICK = 1e-6; // NetworkTables time unit in seconds
    private static final double SEEN_FOR = 0.3, GRAVITY = 9.80665;
    /** The clear square there is for measuring, in meters, until someone changes it on the dashboard. */
    private static final double SPACE = 3;

    private final Supplier<Pose2d> pose;
    private final Supplier<ChassisSpeeds> speeds;
    private final Consumer<ChassisSpeeds> drive;
    private final Consumer<Pose2d> resetPose;
    private final Subsystem[] requirements;
    private final Map<String, Function<Inputs, Command>> actions = new HashMap<>();
    private final Map<String, BooleanSupplier> conditions = new HashMap<>();
    private final Map<Integer, Double> tagSeen = new HashMap<>();
    private final NetworkTable table = NetworkTableInstance.getDefault().getTable("StealthyPlot");
    /** The slowest loop of the last auto in milliseconds. A robot loop has 20. */
    private final DoublePublisher slowestOut = table.getDoubleTopic("slowestLoopMs").publish();
    private final StringPublisher statusOut = table.getStringTopic("status").publish();
    private Model.Project project;
    private RobotLink link;
    /** The auto that is running, or null. */
    private AutoCommand running;
    private int beat;
    private DoubleEntry space;
    private double told = Double.NaN;
    private StringSubscriber picked;
    private StringPublisher active;
    private String fallback = "";
    private double lastTag = Double.NEGATIVE_INFINITY, lastHeading = Double.NEGATIVE_INFINITY;
    /** When addPosition last gave a believable spot. Kept apart from tags, so it never counts as seeing one. */
    private double lastSpot = Double.NEGATIVE_INFINITY;
    private Pose2d lastGiven = new Pose2d();
    private VisionSink positions;
    private boolean warnedSink, warnedClock;
    private final Set<String> limelights = new HashSet<>();
    private final Map<Integer, DigitalInput> sensors = new HashMap<>();
    /** The side an auto started on. It must not change halfway. */
    private Boolean side;
    private boolean warnedIds;
    /** Any reading at all, even one that wasn't believed, in plan coordinates. */
    private SlipWatch.Look look;
    private final TagGate gate = new TagGate(), spotGate = new TagGate();
    private Supplier<Translation2d> felt, torque;
    private final Forces forces = new Forces();
    /** True once the gyro has agreed with the motors, so it can tell when the robot is stuck. */
    private final BooleanPublisher gyroOut = table.getBooleanTopic("gyroTrusted").publish();

    /**
     * @param pose where the robot is, from a pose estimator that tags correct
     * @param speeds robot-relative speeds
     * @param drive drives at field-relative speeds, measured from the blue side
     * @param resetPose sets the robot's position
     * @param requirements the drivetrain subsystem
     */
    public StealthyPlot(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> speeds, Consumer<ChassisSpeeds> drive, Consumer<Pose2d> resetPose, Subsystem... requirements) {
        this.pose = pose;
        this.speeds = speeds;
        this.drive = drive;
        this.resetPose = resetPose;
        this.requirements = requirements;
        try {
            String text = Files.readString(Filesystem.getDeployDirectory().toPath().resolve("stealthyplot/project.json"));
            project = Model.read(text);
            link = new RobotLink(table, text);
        } catch (Exception e) {
            // A bad file must not stop the robot from driving in teleop.
            DriverStation.reportError("StealthyPlot could not load its autos: " + e.getMessage(), false);
            return;
        }
        new Watcher(this::tell);
        Thread t = new Thread(() -> {
            try { Rehearsal.run(project, 5, RobotState::isEnabled); }
            catch (RuntimeException e) { DriverStation.reportWarning("StealthyPlot could not rehearse the autos: " + e, false); }
        }, "StealthyPlot rehearsal");
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY);
        t.start();
    }

    /**
     * Lets the robot notice that its wheels are spinning against something. All values are measured
     * on the robot, x forward and y left. PlotSensors does this for a CTRE swerve.
     *
     * @param felt the gyro's acceleration in g, with gravity taken out
     * @param torque drive motor torque in N·m, averaged over the wheels, pointing the way each wheel pushes
     */
    public void useForces(Supplier<Translation2d> felt, Supplier<Translation2d> torque) {
        if (this.felt == null) new Watcher(this::feel);
        this.felt = felt;
        this.torque = torque;
    }

    /** Shows the planner where the robot is, 25 times a second. The order must match web/src/link.ts. */
    private void tell() {
        if (++beat % 2 != 0) return;
        double now = Timer.getFPGATimestamp(), room = space == null ? SPACE : space.get();
        if (room != told) {
            told = room;
            List<Object> tests = new ArrayList<>();
            for (Measure.Test z : Measure.Test.values()) tests.add(Map.of("id", z.name(), "name", z.label, "needs", z.needs(project.robot())));
            link.tests(Json.write(Map.of("space", room, "tests", tests)));
        }
        Model.Start me = where();
        Runner r = running == null ? null : running.runner;
        Follower on = r == null ? null : r.following();
        link.live(new double[] {me.x(), me.y(), me.h(), me.speed(), flipped() ? 1 : 0, RobotState.isEnabled() ? 1 : 0, r == null ? -1 : r.timeElapsed(),
            on == null ? Double.NaN : on.toX, on == null ? Double.NaN : on.toY,
            look == null ? Double.NaN : look.x(), look == null ? Double.NaN : look.y(), look == null ? -1 : now - look.time(), look != null && lastTag >= look.time() ? 1 : 0,
            RobotController.getBatteryVoltage()},
            tagSeen.entrySet().stream().filter(e -> now - e.getValue() < SEEN_FOR).mapToLong(Map.Entry::getKey).sorted().toArray());
    }

    /** Runs every loop, teleop too, so the gyro has proven itself before it matters. */
    private void feel() {
        if (felt == null || project == null) return;
        Model.Robot r = project.robot();
        Translation2d f = felt.get(), t = torque.get();
        // The plan's red side can be a mirror image, which swaps left and right.
        double left = flipped() && !project.field().rotated() ? -1 : 1, scale = 4 * r.gearing() / r.wheelRadius() / r.mass();
        forces.update(Timer.getFPGATimestamp(), new double[] {f.getX() * GRAVITY, left * f.getY() * GRAVITY}, new double[] {t.getX() * scale, left * t.getY() * scale});
        gyroOut.set(forces.trusted());
    }

    /** Adds something the robot can do. The name must match the planner. */
    public void action(String name, Function<Inputs, Command> make) { actions.put(name, make); }
    /** Adds a yes/no question for decisions. */
    public void condition(String name, BooleanSupplier check) { conditions.put(name, check); }
    /** A sensor on a DIO port, shared by everything that asks for it. A port that is already taken reads false. */
    public BooleanSupplier sensor(int channel) {
        if (!sensors.containsKey(channel)) {
            try { sensors.put(channel, new DigitalInput(channel)); }
            catch (RuntimeException e) { DriverStation.reportError("StealthyPlot can't use DIO " + channel + ", because other code already opened it. Use a function for that check instead.", false); }
        }
        DigitalInput d = sensors.get(channel);
        return d == null ? () -> false : d::get;
    }

    // ---- choosing an auto ----

    public List<String> names() { return project == null ? List.of() : project.autos().stream().filter(a -> !a.block()).map(Model.Auto::name).toList(); }

    /** Puts a list of autos on the dashboard as "StealthyPlot Auto", the four measuring tests below them, and how much space there is for those. */
    public void publishChooser() {
        List<String> names = new ArrayList<>(names());
        fallback = names.isEmpty() ? "" : names.get(0);
        if (project != null) for (Measure.Test z : Measure.Test.values()) names.add(choice(z));
        if (project != null && space == null) {
            DoubleTopic room = NetworkTableInstance.getDefault().getTable("SmartDashboard").getDoubleTopic("StealthyPlot space (m)");
            space = room.getEntry(SPACE);
            space.setDefault(SPACE);
            room.setPersistent(true);
        }
        NetworkTable t = NetworkTableInstance.getDefault().getTable("SmartDashboard").getSubTable("StealthyPlot Auto");
        t.getEntry(".type").setString("String Chooser");
        t.getEntry(".name").setString("StealthyPlot Auto");
        t.getEntry(".controllable").setBoolean(true);
        t.getEntry(".instance").setInteger(0);
        t.getEntry("options").setStringArray(names.toArray(new String[0]));
        t.getEntry("default").setString(fallback);
        active = t.getStringTopic("active").publish();
        active.set(fallback);
        picked = t.getStringTopic("selected").subscribe(fallback);
        new Watcher(() -> active.set(names.contains(picked.get()) ? picked.get() : fallback));
        warnMissing();
    }

    /** The auto picked on the dashboard. */
    public Command selected() {
        if (picked != null && project != null) for (Measure.Test z : Measure.Test.values()) if (picked.get().equals(choice(z))) return measure(z);
        return auto(picked != null && names().contains(picked.get()) ? picked.get() : fallback);
    }

    private String choice(Measure.Test z) { return "Measure " + (z.ordinal() + 1) + ": " + z.label + " (" + z.needs(project.robot()) + " m square)"; }

    /** Measures one thing about the robot for the planner. It does nothing during a match, or when it doesn't fit in the space on the dashboard. */
    public Command measure(Measure.Test test) { return new MeasureCommand(test); }

    /** An auto by name. */
    public Command auto(String name) {
        if (project != null) for (Model.Auto a : project.autos()) if (a.name().equals(name) && !a.block()) return new AutoCommand(a);
        return Commands.runOnce(() -> DriverStation.reportError("StealthyPlot has no auto named \"" + name + "\"", false));
    }

    private void warnMissing() {
        if (project == null) return;
        for (Model.Action a : project.actions().values()) if (!actions.containsKey(a.name())) DriverStation.reportWarning("StealthyPlot: no code for the action \"" + a.name() + "\". It will be skipped.", false);
        for (String c : project.conditions().values()) if (!conditions.containsKey(c)) DriverStation.reportWarning("StealthyPlot: no code for the check \"" + c + "\". It will always be No.", false);
    }

    // ---- blue coordinates ----

    private boolean flipped() { return side != null ? side : DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red; }

    private Model.Pose toPlan(Pose2d p) {
        Model.Field f = project.field();
        double x = p.getX(), y = p.getY(), h = p.getRotation().getRadians();
        if (f.centerOrigin()) { x += f.length() / 2; y += f.width() / 2; }
        return flipped() ? flip(x, y, h) : new Model.Pose(x, y, h);
    }
    private Pose2d toRobot(Model.Pose p) {
        Model.Field f = project.field();
        Model.Pose q = flipped() ? flip(p.x(), p.y(), p.h()) : p;
        return new Pose2d(q.x() - (f.centerOrigin() ? f.length() / 2 : 0), q.y() - (f.centerOrigin() ? f.width() / 2 : 0), new Rotation2d(q.h()));
    }
    /** Its own inverse, so it works in both directions. */
    private Model.Pose flip(double x, double y, double h) {
        Model.Field f = project.field();
        return f.rotated() ? new Model.Pose(f.length() - x, f.width() - y, PathPlan.wrap(h + Math.PI)) : new Model.Pose(f.length() - x, y, PathPlan.wrap(Math.PI - h));
    }
    private Model.Start where() {
        Pose2d now = pose.get();
        Model.Pose p = toPlan(now);
        ChassisSpeeds v = speeds.get();
        double c = Math.cos(p.h()), s = Math.sin(p.h()), left = flipped() && !project.field().rotated() ? -1 : 1;
        double fx = v.vxMetersPerSecond * c - left * v.vyMetersPerSecond * s, fy = v.vxMetersPerSecond * s + left * v.vyMetersPerSecond * c, speed = Math.hypot(fx, fy);
        return new Model.Start(p.x(), p.y(), p.h(), speed < 0.1 ? 0 : speed, speed < 0.1 ? p.h() : Math.atan2(fy, fx));
    }

    // ---- running ----

    private final class AutoCommand extends Command implements Runner.Body {
        private final Model.Auto auto;
        private Runner runner;
        private boolean over;
        private double slowest;
        /** Counts loops, to keep a new action from starting in the same loop as another one is stopped. */
        private int loop, stopped;
        private String latest, match;

        AutoCommand(Model.Auto auto) {
            this.auto = auto;
            setName("StealthyPlot: " + auto.name());
            addRequirements(requirements);
        }
        @Override public void initialize() {
            over = false;
            slowest = loop = 0;
            stopped = -1;
            latest = null;
            side = null;
            side = flipped();
            // Tags or addPosition already know where the robot is. Without them, trust that it was placed on its start.
            // A tag can know the spot without knowing which way it faces, so those are separate.
            boolean spot = now() - Math.max(lastTag, lastSpot) < 2, facing = now() - lastHeading < 2;
            if (!spot || !facing) {
                Model.Pose at = auto.start(), me = toPlan(pose.get());
                resetPose.accept(toRobot(new Model.Pose(spot ? me.x() : at.x(), spot ? me.y() : at.y(), at.h())));
            }
            runner = new Runner(project, auto, this);
            running = this;
            boolean fms = DriverStation.isFMSAttached();
            match = fms ? DriverStation.getMatchType().name().substring(0, 1) + DriverStation.getMatchNumber() : "";
        }
        @Override public void execute() {
            long t = System.nanoTime();
            loop++;
            Pose2d at = pose.get();
            if (!Double.isFinite(at.getX()) || !Double.isFinite(at.getY()) || !Double.isFinite(at.getRotation().getRadians())) {
                // Steering by a broken position could send it anywhere.
                drive.accept(new ChassisSpeeds());
                statusOut.set("Stopped: the drivetrain doesn't know where it is");
                return;
            }
            over = runner.tick();
            slowest = Math.max(slowest, (System.nanoTime() - t) / 1e6);
            statusOut.set(runner.status);
        }
        @Override public boolean isFinished() { return over; }
        @Override public void end(boolean interrupted) {
            runner.cancel();
            running = null;
            save(runner, flipped(), match);
            side = null;
            statusOut.set("");
            slowestOut.set(slowest);
            if (interrupted && RobotState.isAutonomous() && RobotState.isEnabled())
                DriverStation.reportWarning("StealthyPlot's auto was cut off by something else that uses the drivetrain." + (latest == null ? "" : " The last action it started was \"" + latest + "\"."), false);
        }

        private void save(Runner done, boolean red, String match) {
            if (done.log.seconds() < 0.3) return;
            long when = System.currentTimeMillis();
            link.run(() -> {
                Map<String, Object> m = new LinkedHashMap<>();
                m.put("version", 1);
                m.put("auto", auto.id());
                m.put("name", auto.name());
                m.put("when", when);
                m.put("match", match);
                m.put("red", red);
                m.put("limit", project.autoSeconds());
                m.putAll(done.log.result());
                return m;
            });
        }

        @Override public double now() { return Timer.getFPGATimestamp(); }
        @Override public Model.Start where() { return StealthyPlot.this.where(); }
        @Override public void drive(double vx, double vy, double omega) {
            if (flipped()) {
                vx = -vx;
                if (project.field().rotated()) vy = -vy; else omega = -omega;
            }
            drive.accept(new ChassisSpeeds(vx, vy, omega));
        }
        @Override public double[] accel() { return forces.felt(); }
        @Override public double[] push() { return forces.push(); }
        @Override public SlipWatch.Look look() { return look; }
        @Override public double believed() { return lastTag; }
        @Override public double volts() { return RobotController.getBatteryVoltage(); }
        @Override public void correct(double x, double y) { resetPose.accept(toRobot(new Model.Pose(x, y, StealthyPlot.this.where().h()))); }
        @Override public boolean check(String name) { BooleanSupplier c = conditions.get(name); return c != null && c.getAsBoolean(); }
        @Override public boolean seesTag(int tag) {
            double t = now() - SEEN_FOR;
            if (tag != 0 && !warnedIds && tagSeen.isEmpty() && lastTag > t) {
                warnedIds = true;
                DriverStation.reportWarning("StealthyPlot sees tags but not which ones, so a check for one tag is always No. Call sawTags where you call addTagReading.", false);
            }
            return tag == 0 ? lastTag > t : tagSeen.getOrDefault(tag, Double.NEGATIVE_INFINITY) > t;
        }
        @Override public Runner.Running start(String name, List<Object> args, boolean held) {
            latest = name;
            Function<Inputs, Command> make = actions.get(name);
            Command made;
            try {
                made = make == null ? null : make.apply(new Inputs(args, held));
                if (made == null) return finished();
                CommandScheduler.getInstance().requireNotComposed(made);
            } catch (RuntimeException e) {
                // One broken action must not take the whole robot down.
                DriverStation.reportError("StealthyPlot skipped \"" + name + "\": " + e, e.getStackTrace());
                return finished();
            }
            if (!Collections.disjoint(made.getRequirements(), getRequirements())) {
                DriverStation.reportError("StealthyPlot skipped \"" + name + "\" because it also uses the drivetrain.", false);
                return finished();
            }
            return new Launched(made);
        }
        /** One action. The scheduler runs it, so default commands pause and resume as they normally would. */
        private final class Launched implements Runner.Running {
            private final Command c;
            private boolean sent, seen, dead;
            private int idle;
            Launched(Command c) { this.c = c; go(); }
            private void go() {
                // The scheduler starts new commands before it stops old ones. In the same loop, the old
                // one's ending would switch off a motor that the new one just switched on.
                if (stopped == loop) return;
                sent = true;
                CommandScheduler.getInstance().schedule(c);
            }
            @Override public boolean tick() {
                if (dead) return true;
                if (!sent) { go(); return false; }
                if (c.isScheduled()) { seen = true; return false; }
                return seen || ++idle > 3;
            }
            @Override public void cancel() {
                dead = true;
                if (sent) { c.cancel(); stopped = loop; }
            }
        }
        private Runner.Running finished() {
            return new Runner.Running() {
                @Override public boolean tick() { return true; }
                @Override public void cancel() {}
            };
        }
    }

    /** Runs {@link Measure}. It works in the robot's own coordinates, so the alliance doesn't matter. */
    private final class MeasureCommand extends Command {
        private Measure m;
        private double home;
        private boolean over;
        private final Measure.Test test;
        MeasureCommand(Measure.Test test) { this.test = test; setName("StealthyPlot: measure " + test.label); addRequirements(requirements); }
        @Override public void initialize() {
            m = null;
            over = project == null || DriverStation.isFMSAttached();
            if (over) { DriverStation.reportError("StealthyPlot only measures the robot outside of a match.", false); return; }
            home = pose.get().getRotation().getRadians();
            m = new Measure(test, project.robot(), space == null ? SPACE : space.get(), Timer.getFPGATimestamp(), home);
        }
        @Override public void execute() {
            if (over) return;
            ChassisSpeeds is = speeds.get();
            double[] g = forces.felt();
            over = m.update(Timer.getFPGATimestamp(), pose.get().getRotation().getRadians(), is.vxMetersPerSecond, is.omegaRadiansPerSecond, g == null ? Double.NaN : g[0], RobotController.getBatteryVoltage());
            drive.accept(new ChassisSpeeds(m.v * Math.cos(home), m.v * Math.sin(home), m.omega));
            statusOut.set(m.status);
        }
        @Override public boolean isFinished() { return over; }
        @Override public void end(boolean interrupted) {
            drive.accept(new ChassisSpeeds());
            if (m == null) return;
            if (interrupted) statusOut.set("Measuring was cut off. Run it again.");
            else if (m.failed != null) DriverStation.reportWarning("StealthyPlot: " + m.status, false);
            else {
                Map<String, Object> r = new LinkedHashMap<>(m.result());
                r.put("when", System.currentTimeMillis());
                link.measured(test.name(), r);
            }
        }
    }

    /** Runs something every loop without the team having to call it. */
    private static final class Watcher extends SubsystemBase {
        private final Runnable each;
        Watcher(Runnable each) { this.each = each; }
        @Override public void periodic() { each.run(); }
    }

    /** Runs something every loop, in teleop and while disabled too. Handy for reading a sensor. */
    public void eachLoop(Runnable what) { new Watcher(what); }

    // ---- positions from anything ----

    /** Where {@link #addPosition} sends what it believes. PlotCameras does this. */
    public void sendPositionsTo(VisionSink sink) { positions = sink; }

    /**
     * Offers a position from anything that knows where the robot is on the field, such as a headset or
     * your own camera code. It is blended with the wheels and gyro, and never replaces them, so nothing
     * bad happens when it stops sending. Impossible readings are dropped. The heading isn't used.
     *
     * <p>The position must already be a place on the field. Something that only counts from where it was
     * switched on has to be told its place first.
     *
     * @param where the robot's center in meters, measured from the blue corner on both alliances
     * @param when when it was measured, in Timer.getFPGATimestamp() seconds
     * @param howSure how many meters it may be off. Smaller is trusted more. A good tag reading is about 0.05
     */
    public void addPosition(Pose2d where, double when, double howSure) {
        double x = where.getX(), y = where.getY(), now = Timer.getFPGATimestamp();
        if (positions == null) {
            if (!warnedSink) DriverStation.reportError("StealthyPlot can't use addPosition yet. Call PlotCameras.add or sendPositionsTo first.", false);
            warnedSink = true;
            return;
        }
        if (!Double.isFinite(x) || !Double.isFinite(y) || (x == 0 && y == 0) || !Double.isFinite(howSure) || howSure <= 0) return;
        if (!(Math.abs(now - when) < 1)) {
            if (!warnedClock) DriverStation.reportWarning("StealthyPlot ignored a position measured " + (now - when) + " s ago. The time given to addPosition must be in Timer.getFPGATimestamp() seconds.", false);
            warnedClock = true;
            return;
        }
        ChassisSpeeds v = speeds.get();
        // The robot is moving but this hasn't changed at all, so its source has frozen.
        boolean frozen = where.equals(lastGiven) && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) > 0.1;
        lastGiven = where;
        if (frozen) return;
        double off = Math.max(0.01, howSure);
        if (project != null) {
            // The same sanity checks as one clear, close tag.
            if (Double.isNaN(spotGate.judge(project, x, y, fromCorner(), 1, 0, 0, v.omegaRadiansPerSecond, RobotState.isEnabled(), now))) return;
            where = toOrigin(where);
        }
        lastSpot = now;
        positions.add(where, when, VecBuilder.fill(off, off, 1e6));
    }

    /** Where the robot thinks it is, measured from the blue corner. */
    private Model.Start fromCorner() {
        Model.Field f = project.field();
        Pose2d now = pose.get();
        return new Model.Start(now.getX() + (f.centerOrigin() ? f.length() / 2 : 0), now.getY() + (f.centerOrigin() ? f.width() / 2 : 0), 0, 0, 0);
    }
    /** From blue-corner coordinates to the ones the robot code uses. */
    private Pose2d toOrigin(Pose2d p) {
        Model.Field f = project.field();
        return f.centerOrigin() ? new Pose2d(p.getX() - f.length() / 2, p.getY() - f.width() / 2, p.getRotation()) : p;
    }

    // ---- AprilTags ----

    /**
     * Offers one camera reading, in blue-corner field coordinates. Bad readings are dropped and good
     * ones are weighted by tag count and distance. PlotCameras uses this for PhotonVision, and your own camera
     * code can too, together with {@link #sawTags}.
     *
     * @param useHeading also correct the heading. Best left false unless two or more tags are in view.
     */
    public void addTagReading(Pose2d reading, double timestampSeconds, int tags, double averageDistance, double ambiguity, boolean useHeading, VisionSink sink) {
        if (project == null) {
            // No autos, but teleop still wants to know where it is.
            if (tags < 1 || averageDistance > 5 || (tags == 1 && ambiguity > 0.4) || !Double.isFinite(reading.getX() + reading.getY()) || (reading.getX() == 0 && reading.getY() == 0)) return;
            double off = Math.max(0.03, 0.04 * (1 + averageDistance * averageDistance) / (tags * tags));
            sink.add(reading, timestampSeconds, VecBuilder.fill(off, off, useHeading ? Math.max(0.05, off * 1.5) : 1e6));
            return;
        }
        Pose2d p = toOrigin(reading);
        if (tags > 0 && averageDistance <= project.tuning().tagRange() && ambiguity <= 0.4) {
            Model.Pose q = toPlan(p);
            look = new SlipWatch.Look(Timer.getFPGATimestamp(), q.x(), q.y());
        }
        double trust = gate.judge(project, reading.getX(), reading.getY(), fromCorner(),
            tags, averageDistance, ambiguity, speeds.get().omegaRadiansPerSecond, RobotState.isEnabled(), Timer.getFPGATimestamp());
        if (Double.isNaN(trust)) return;
        lastTag = Timer.getFPGATimestamp();
        if (useHeading) lastHeading = lastTag;
        sink.add(p, timestampSeconds, VecBuilder.fill(trust, trust, useHeading ? Math.max(0.05, trust * 1.5) : 1e6));
    }

    /** Says which tags a camera sees right now, for "cameras see tag 5" decisions. addLimelight does this by itself. */
    public void sawTags(int... ids) { for (int id : ids) tagSeen.put(id, Timer.getFPGATimestamp()); }

    /** Reads a Limelight by its network name. Its field map must be loaded and its position on the robot set. Adding one twice is harmless. */
    public void addLimelight(String name, VisionSink sink) {
        if (!limelights.add(name)) return;
        NetworkTable t = NetworkTableInstance.getDefault().getTable(name);
        DoubleArraySubscriber full = t.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0]);
        DoubleArraySubscriber steady = t.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[0]);
        DoubleArraySubscriber raw = t.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]);
        DoubleArrayPublisher facing = t.getDoubleArrayTopic("robot_orientation_set").publish();
        long[] last = {0};
        new Watcher(() -> {
            facing.set(new double[] {pose.get().getRotation().getDegrees(), 0, 0, 0, 0, 0});
            // Until the match starts, tags also set the heading. After that the gyro is better at it.
            boolean set = !RobotState.isEnabled();
            TimestampedDoubleArray r = (set ? full : steady).getAtomic();
            if (r.timestamp == last[0] || r.value.length < 10) return;
            last[0] = r.timestamp;
            int tags = (int) r.value[7];
            double worst = 0, now = Timer.getFPGATimestamp();
            double[] ids = raw.get();
            for (int i = 0; i + 6 < ids.length; i += 7) { worst = Math.max(worst, ids[i + 6]); tagSeen.put((int) ids[i], now); }
            boolean heading = set && (tags >= 2 || (worst < 0.2 && r.value[9] < 3));
            // The steady reading takes its heading from the gyro, so ambiguity does not apply to it.
            addTagReading(new Pose2d(r.value[0], r.value[1], Rotation2d.fromDegrees(r.value[5])), r.timestamp * NT_TICK - r.value[6] / 1000, tags, r.value[9], set ? worst : 0, heading, sink);
        });
    }
}
