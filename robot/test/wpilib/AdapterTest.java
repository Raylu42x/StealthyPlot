package stealthyplot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj2.command.*;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.*;
import stealthyplot.core.Measure;
import stealthyplot.core.Model;

/** Runs the exported sample auto inside the WPILib simulator. See ARCHITECTURE.md. */
class AdapterTest {
    static double wallX, wallY;
    static int blockedLoops;
    static class Drive extends SubsystemBase {
        Pose2d pose = new Pose2d();
        ChassisSpeeds field = new ChassisSpeeds();
        void step() {
            Pose2d next = new Pose2d(pose.getX() + field.vxMetersPerSecond * 0.02, pose.getY() + field.vyMetersPerSecond * 0.02, pose.getRotation().plus(new Rotation2d(field.omegaRadiansPerSecond * 0.02)));
            if (Math.abs(next.getX() - wallX) < 0.8 && Math.abs(next.getY() - wallY) < 0.8) blockedLoops++; else pose = next;
        }
    }
    static final double L = 16.541, W = 8.069;
    Drive drive;
    List<String> log;
    SubsystemBase shooter;
    int defaults;

    @BeforeEach void setup() {
        assertTrue(HAL.initialize(500, 0));
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.pauseTiming();
        DriverStationSim.resetData();
        drive = new Drive();
        shooter = new SubsystemBase() {};
        defaults = 0;
        wallX = wallY = -99;
        blockedLoops = 0;
        shooter.setDefaultCommand(shooter.run(() -> defaults++));
        log = new ArrayList<>();
    }

    StealthyPlot plot(boolean fuel) {
        StealthyPlot p = new StealthyPlot(() -> drive.pose, () -> ChassisSpeeds.fromFieldRelativeSpeeds(drive.field, drive.pose.getRotation()), s -> drive.field = s, q -> { log.add("reset"); drive.pose = q; }, drive);
        p.action("Shoot", in -> shooter.runOnce(() -> log.add("shoot")).andThen(shooter.idle().withTimeout(0.5)));
        p.action("Intake", in -> Commands.startEnd(() -> log.add("intake on"), () -> log.add("intake off")));
        p.action("Spin up shooter", in -> Commands.runOnce(() -> log.add("spin " + in.number(0))));
        p.condition("Has fuel", () -> fuel);
        return p;
    }
    void enable(AllianceStationID side) {
        DriverStationSim.setAllianceStationId(side);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }
    double run(Command c, double max) {
        double t0 = Timer.getFPGATimestamp();
        CommandScheduler.getInstance().schedule(c);
        do {
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            drive.step();
        } while (c.isScheduled() && Timer.getFPGATimestamp() - t0 < max);
        return Timer.getFPGATimestamp() - t0;
    }

    @Test void blue() {
        enable(AllianceStationID.Blue1);
        double t = run(plot(true).auto("Right trench sweep"), 20);
        System.out.println("blue " + t + " " + log + " " + drive.pose);
        assertEquals(List.of("reset", "spin 60.0", "shoot", "intake on", "intake off", "shoot"), log);
        assertEquals(2.6, drive.pose.getX(), 0.06);
        assertEquals(2.3, drive.pose.getY(), 0.06);
        assertTrue(t < 12 && defaults > 50, "default command keeps running between shots");
        assertEquals(0, drive.field.vxMetersPerSecond);
    }
    @Test void goesAroundSomethingParkedInTheWay() {
        enable(AllianceStationID.Red1);
        wallX = L - 5.6; wallY = W - 0.75; // on the way to the middle, seen from red
        double t = run(plot(true).auto("Right trench sweep"), 25);
        System.out.println("blocked " + t + " " + drive.pose + " slowest loop " + NetworkTableInstance.getDefault().getTable("StealthyPlot").getEntry("slowestLoopMs").getDouble(-1) + " ms");
        assertTrue(blockedLoops > 5, "it really was in the way");
        assertEquals(L - 2.6, drive.pose.getX(), 0.08);
        assertEquals(W - 2.3, drive.pose.getY(), 0.08);
    }
    @Test void withNoFuelItGoesDeeperThenRejoins() {
        enable(AllianceStationID.Blue1);
        double t = run(plot(false).auto("Right trench sweep"), 20);
        System.out.println("no fuel " + t + " " + log + " " + drive.pose);
        assertEquals("shoot", log.get(log.size() - 1));
        assertEquals(2.6, drive.pose.getX(), 0.08);
        assertEquals(2.3, drive.pose.getY(), 0.08);
    }
    @Test void redIsTheSameAutoTurnedAround() {
        enable(AllianceStationID.Red1);
        run(plot(true).auto("Right trench sweep"), 20);
        assertEquals(L - 2.6, drive.pose.getX(), 0.06);
        assertEquals(W - 2.3, drive.pose.getY(), 0.06);
        double blueHeading = Math.atan2(4.035 - 2.3, 4.626 - 2.6);
        assertEquals(0, drive.pose.getRotation().minus(new Rotation2d(blueHeading + Math.PI)).getRadians(), 0.06);
    }
    @Test void chooserPicksAndUnknownNamesAreSafe() {
        enable(AllianceStationID.Blue1);
        StealthyPlot p = plot(false);
        p.publishChooser();
        var t = NetworkTableInstance.getDefault().getTable("SmartDashboard").getSubTable("StealthyPlot Auto");
        String[] options = t.getEntry("options").getStringArray(new String[0]);
        assertEquals(5, options.length);
        assertEquals("Right trench sweep", options[0]);
        t.getEntry("selected").setString(options[1]);
        assertTrue(p.selected().getName().contains("measure"));
        t.getEntry("selected").setString("nonsense");
        assertTrue(p.selected().getName().contains("Right trench sweep"));
        run(p.auto("nope"), 1);
    }
    @Test void missingCodeIsSkippedNotFatal() {
        enable(AllianceStationID.Blue1);
        StealthyPlot p = new StealthyPlot(() -> drive.pose, () -> new ChassisSpeeds(), s -> drive.field = s, q -> drive.pose = q, drive);
        assertTrue(run(p.auto("Right trench sweep"), 20) < 15);
    }
    @Test void limelightReadingsReachTheEstimator() {
        enable(AllianceStationID.Blue1);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        StealthyPlot p = plot(true);
        List<Pose2d> got = new ArrayList<>();
        List<Double> trust = new ArrayList<>(), when = new ArrayList<>();
        p.addLimelight("limelight-test", (q, time, dev) -> { got.add(q); trust.add(dev.get(0, 0)); when.add(Timer.getFPGATimestamp() - time); });
        var t = NetworkTableInstance.getDefault().getTable("limelight-test");
        t.getEntry("rawfiducials").setDoubleArray(new double[] {26, 0, 0, 1, 2, 2, 0.05, 25, 0, 0, 1, 2, 2, 0.05});
        t.getEntry("botpose_wpiblue").setDoubleArray(new double[] {3, 4, 0, 0, 0, 90, 30, 2, 0.3, 2, 1});
        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().run();
        assertEquals(1, got.size(), "one reading, used once");
        assertEquals(3, got.get(0).getX(), 1e-9);
        assertTrue(trust.get(0) < 0.2);
        assertEquals(0.03, when.get(0), 0.02);
        t.getEntry("botpose_wpiblue").setDoubleArray(new double[] {-5, 4, 0, 0, 0, 90, 30, 2, 0.3, 2, 1});
        CommandScheduler.getInstance().run();
        assertEquals(1, got.size(), "a reading off the field is dropped");
        // Tags know the position, so the auto must not overwrite it with its start.
        drive.pose = new Pose2d(3.3, 0.7, new Rotation2d());
        enable(AllianceStationID.Blue1);
        run(p.auto("Right trench sweep"), 0.1);
        assertFalse(log.contains("reset"));
    }

    @Test void positionsFromAnythingAreCheckedThenBlended() {
        enable(AllianceStationID.Blue1);
        StealthyPlot p = plot(true);
        drive.pose = new Pose2d(3, 4, new Rotation2d());
        List<Pose2d> got = new ArrayList<>();
        List<Matrix<N3, N1>> trust = new ArrayList<>();
        double now = Timer.getFPGATimestamp();
        p.addPosition(new Pose2d(3.1, 4, new Rotation2d()), now, 0.02); // nowhere to send it yet, and that must not crash
        p.sendPositionsTo((q, t, d) -> { got.add(q); trust.add(d); });
        p.addPosition(new Pose2d(3.1, 4, new Rotation2d()), now, 0.02);
        assertEquals(1, got.size());
        assertEquals(0.02, trust.get(0).get(0, 0), 1e-9);
        assertTrue(trust.get(0).get(2, 0) > 1000, "the gyro keeps the heading");
        for (Pose2d bad : List.of(new Pose2d(), new Pose2d(-3, 4, new Rotation2d()), new Pose2d(3, 40, new Rotation2d()), new Pose2d(Double.NaN, 4, new Rotation2d()), new Pose2d(8, 4, new Rotation2d())))
            p.addPosition(bad, now, 0.02);
        p.addPosition(new Pose2d(3.2, 4, new Rotation2d()), now - 30, 0.02);
        p.addPosition(new Pose2d(3.2, 4, new Rotation2d()), now, Double.NaN);
        p.addPosition(new Pose2d(3.2, 4, new Rotation2d()), now, 0);
        assertEquals(1, got.size(), "impossible, far-off, old and unsure readings are dropped");
        p.addPosition(new Pose2d(3.2, 4, new Rotation2d()), now, 0.02);
        drive.field = new ChassisSpeeds(1, 0, 0);
        p.addPosition(new Pose2d(3.2, 4, new Rotation2d()), now, 0.02);
        assertEquals(2, got.size(), "a source that froze while the robot drives is dropped");
        p.addPosition(new Pose2d(3.22, 4, new Rotation2d()), now, 0.02);
        assertEquals(3, got.size());
    }
    @Test void aKnownPositionIsNotOverwrittenButIsNotATagEither() throws Exception {
        enable(AllianceStationID.Red1);
        StealthyPlot p = with(new Model.Wait(0.2));
        p.sendPositionsTo((q, t, d) -> {});
        drive.pose = new Pose2d(L - 6, W - 2.4, new Rotation2d(0.4));
        p.addPosition(drive.pose, Timer.getFPGATimestamp(), 0.05);
        run(p.auto("test"), 0.1);
        assertEquals(L - 6, drive.pose.getX(), 0.05, "it stays where it was told it is");
        assertEquals(0, drive.pose.getRotation().minus(Rotation2d.kPi).getRadians(), 0.05, "the heading still comes from the start");
        var f = StealthyPlot.class.getDeclaredField("lastTag");
        f.setAccessible(true);
        assertEquals(Double.NEGATIVE_INFINITY, f.getDouble(p));
    }
    @Test void theCamerasFileConnectsTheLimelightOnce() {
        enable(AllianceStationID.Blue1);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        StealthyPlot p = plot(true);
        List<Pose2d> got = new ArrayList<>();
        frc.robot.PlotCameras.add(p, (q, t, d) -> got.add(q));
        p.addLimelight("limelight", (q, t, d) -> got.add(q)); // an older RobotContainer still has this line
        NetworkTableInstance.getDefault().getTable("limelight").getEntry("botpose_wpiblue").setDoubleArray(new double[] {3, 4, 0, 0, 0, 90, 30, 2, 0.3, 2, 1});
        CommandScheduler.getInstance().run();
        assertEquals(1, got.size());
    }

    @Test void theRunIsRecordedAndSentToThePlanner() throws Exception {
        enable(AllianceStationID.Red1);
        var t = NetworkTableInstance.getDefault().getTable("StealthyPlot");
        StealthyPlot p = plot(true);
        run(p.auto("Right trench sweep"), 20);
        double[] live = t.getEntry("live").getDoubleArray(new double[0]);
        assertEquals(14, live.length);
        assertEquals(2.6, live[0], 0.1, "shown the way it was drawn, also on red");
        assertEquals(1, live[4]);
        String list = "[]";
        for (int i = 0; i < 100 && list.equals("[]"); i++) { Thread.sleep(20); list = t.getEntry("runList").getString("[]"); }
        var about = (Map<?, ?>) ((List<?>) stealthyplot.core.Json.parse(list)).get(0);
        assertEquals("Right trench sweep", about.get("name"));
        assertEquals(true, about.get("red"));
        var run = (Map<?, ?>) stealthyplot.core.Json.parse(t.getEntry("runs/" + about.get("key")).getString(""));
        List<?> x = (List<?>) run.get("x");
        assertTrue(x.size() > 200, "rows " + x.size());
        assertEquals(3.4, (Double) x.get(0), 0.1);
        assertEquals(2.6, (Double) x.get(x.size() - 1), 0.1);
    }
    @Test void measuresOneThingAtATimeButNeverInAMatch() throws Exception {
        enable(AllianceStationID.Blue1);
        var t = NetworkTableInstance.getDefault().getTable("StealthyPlot");
        var room = NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("StealthyPlot space (m)");
        room.setDouble(3);
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.notifyNewData();
        StealthyPlot p = plot(true);
        p.publishChooser();
        assertTrue(run(p.measure(Measure.Test.WHEELS), 60) < 0.1, "not in a match");
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.notifyNewData();
        SimHooks.stepTiming(0.1);
        drive.pose = new Pose2d(3, 4, new Rotation2d(Math.PI / 2));
        room.setDouble(2);
        assertTrue(run(p.measure(Measure.Test.RUN), 60) < 0.1, "doesn't fit");
        assertTrue(t.getEntry("status").getString("").contains("Skipped"), t.getEntry("status").getString(""));
        assertEquals(4, drive.pose.getY(), 1e-9);
        assertTrue(t.getEntry("measureTests").getString("").contains("\"space\":2"), t.getEntry("measureTests").getString(""));
        room.setDouble(3);
        assertTrue(run(p.measure(Measure.Test.WHEELS), 60) > 5);
        assertEquals(4, drive.pose.getY(), 0.01, "turns in place");
        double facing = drive.pose.getRotation().getRadians();
        run(p.measure(Measure.Test.RUN), 60);
        double far = Math.hypot(drive.pose.getX() - 3, drive.pose.getY() - 4);
        assertTrue(far > 0.8 && far < 1.9, "went " + far);
        assertEquals(0, -Math.sin(facing) * (drive.pose.getX() - 3) + Math.cos(facing) * (drive.pose.getY() - 4), 0.1, "the way it faces");
        String all = "";
        for (int i = 0; i < 100 && !all.contains("RUN"); i++) { Thread.sleep(20); all = t.getEntry("measured").getString(""); }
        assertTrue(all.contains("\"wheels\":1") && all.contains("\"brake\":"), "keeps both: " + all);
    }

    /** The same field and robot, with an auto made of these steps. */
    StealthyPlot with(Model.Step... steps) throws Exception {
        StealthyPlot p = plot(true);
        var f = StealthyPlot.class.getDeclaredField("project");
        f.setAccessible(true);
        Model.Project q = (Model.Project) f.get(p);
        var auto = new Model.Auto("t", "test", new Model.Pose(6.5, 2, 0), List.of(steps), false);
        f.set(p, new Model.Project(q.autoSeconds(), q.field(), q.robot(), q.tuning(), Map.of("a", new Model.Action("First", 1, List.of()), "b", new Model.Action("Second", 1, List.of())), Map.of(), List.of(auto), q.tags(), q.cameras()));
        return p;
    }
    static Model.Act act(String id, Double timeout) { return new Model.Act(id, true, timeout, null); }
    static Model.Drive drive(double x, Model.Event... events) { return new Model.Drive("go", List.of(new Model.Point(x, 2, 0.0, null, null, null)), null, 0, null, null, null, List.of(events), List.of(), true, 1); }

    @Test void oneTagKnowsTheSpotButNotTheHeading() {
        enable(AllianceStationID.Red1);
        StealthyPlot p = plot(true);
        drive.pose = new Pose2d(L - 3.3, W - 0.7, new Rotation2d(0.3)); // the gyro woke up facing the wrong way
        p.addTagReading(drive.pose, Timer.getFPGATimestamp(), 1, 3.5, 0.1, false, (q, t, d) -> {});
        run(p.auto("Right trench sweep"), 0.03);
        assertTrue(log.contains("reset"));
        assertEquals(0, drive.pose.getRotation().minus(Rotation2d.kPi).getRadians(), 0.05);
        assertEquals(L - 3.3, drive.pose.getX(), 0.1);
    }
    @Test void aStoredCommandCanRunTwiceAndABrokenActionIsSkipped() throws Exception {
        enable(AllianceStationID.Blue1);
        StealthyPlot p = with(act("a", null), act("a", null), act("b", null), act("a", null));
        Command stored = shooter.runOnce(() -> log.add("first"));
        p.action("First", in -> stored);
        p.action("Second", in -> { throw new IllegalStateException("oops"); });
        assertTrue(run(p.auto("test"), 5) < 2);
        assertEquals(List.of("reset", "first", "first", "first"), log);
        StealthyPlot q = with(act("a", null), act("b", null));
        Command inner = Commands.none();
        Commands.sequence(inner);
        q.action("First", in -> inner);
        q.action("Second", in -> Commands.runOnce(() -> log.add("still here")));
        run(q.auto("test"), 5);
        assertTrue(log.contains("still here"));
    }
    @Test void stoppingOneActionDoesNotSwitchOffTheNext() throws Exception {
        enable(AllianceStationID.Blue1);
        double[] motor = {0}, during = {9};
        StealthyPlot p = with(act("a", 0.3), act("b", 0.5));
        p.action("First", in -> Commands.startEnd(() -> motor[0] = 0.5, () -> motor[0] = 0));
        p.action("Second", in -> Commands.startEnd(() -> motor[0] = 0.7, () -> motor[0] = 0).alongWith(Commands.run(() -> during[0] = Math.min(during[0], motor[0]))));
        run(p.auto("test"), 5);
        assertEquals(0.7, during[0], 1e-9);
        assertEquals(0, motor[0], 1e-9);
    }
    @Test void aHeldActionIsToldSo() throws Exception {
        enable(AllianceStationID.Blue1);
        List<Boolean> held = new ArrayList<>();
        StealthyPlot p = with(drive(9, new Model.Event("a", 0.1, 0.9, null), new Model.Event("a", 0.5, null, null)), act("a", null));
        p.action("First", in -> { held.add(in.held()); return Commands.none(); });
        run(p.auto("test"), 5);
        assertEquals(List.of(true, false, false), held);
    }
    @Test void sensorsAreSharedAndATakenPortIsNotFatal() {
        StealthyPlot p = plot(true);
        DIOSim port = new DIOSim(3);
        p.sensor(3);
        port.setValue(false);
        assertFalse(p.sensor(3).getAsBoolean());
        port.setValue(true);
        assertTrue(p.sensor(3).getAsBoolean());
        try (var mine = new edu.wpi.first.wpilibj.DigitalInput(4)) { assertFalse(p.sensor(4).getAsBoolean()); }
    }
    @Test void tagsStillHelpTeleopWithoutAnyAutos() throws Exception {
        StealthyPlot p = plot(true);
        var f = StealthyPlot.class.getDeclaredField("project");
        f.setAccessible(true);
        f.set(p, null);
        List<Pose2d> got = new ArrayList<>();
        p.addTagReading(new Pose2d(3, 4, new Rotation2d()), 0, 2, 2, 0, false, (q, t, d) -> got.add(q));
        p.addTagReading(new Pose2d(), 0, 2, 2, 0, false, (q, t, d) -> got.add(q));
        assertEquals(1, got.size());
    }
    @Test void aBrokenPositionStopsTheRobot() throws Exception {
        enable(AllianceStationID.Blue1);
        Command c = with(drive(12)).auto("test");
        run(c, 0.5);
        assertTrue(drive.field.vxMetersPerSecond > 0.5);
        drive.pose = new Pose2d(Double.NaN, 2, new Rotation2d());
        CommandScheduler.getInstance().run();
        assertEquals(0, drive.field.vxMetersPerSecond);
        c.cancel();
    }
    @Test void feelsTheWheelsSpinningAndGoesAround() throws Exception {
        enable(AllianceStationID.Blue1);
        // Wheels that spin: the pose runs on while the robot stands still at x = 7.5.
        double[] real = {6.5}, speed = {0}, push = {0};
        StealthyPlot p = with(drive(12));
        p.useForces(() -> new Translation2d((real[0] < 7.5 ? push[0] : 0) / 9.80665, 0), () -> new Translation2d(push[0] * MASS * WHEEL / 4 / GEAR, 0));
        for (int i = 0; i < 20; i++) { push[0] = 6; SimHooks.stepTiming(0.02); CommandScheduler.getInstance().run(); }
        Command c = p.auto("test");
        CommandScheduler.getInstance().schedule(c);
        String status = "";
        for (int i = 0; i < 150 && !status.contains("around"); i++) {
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            double want = drive.field.vxMetersPerSecond;
            push[0] = Math.max(-9, Math.min(9, (want - speed[0]) / 0.1));
            speed[0] = real[0] < 7.5 ? want : 0;
            if (real[0] < 7.5) real[0] += want * 0.02;
            drive.step();
            status = NetworkTableInstance.getDefault().getTable("StealthyPlot").getEntry("status").getString("");
        }
        c.cancel();
        assertTrue(status.contains("around"), status);
        assertEquals(7.5, drive.pose.getX(), 0.35, "and it knows how far it really got");
    }
    static final double MASS = 60, WHEEL = 0.0508, GEAR = 6.746;
}
