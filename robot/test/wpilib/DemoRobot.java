package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj2.command.*;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import stealthyplot.StealthyPlot;
import stealthyplot.core.Measure;
import stealthyplot.core.Model;

/**
 * A pretend robot for trying the planner's "My robot" panel. It measures itself, then runs every auto on blue
 * and on red, over and over. Its real numbers are a bit worse than the planner's, and one spot on the field is
 * blocked for the first run. Start it with robot/demo.sh and connect the planner to "localhost".
 */
public class DemoRobot extends TimedRobot {
    private static final double REAL_WHEEL = 0.97, LATE = 0.05, TOP = 4.3, ACCEL = 7, SPIN = 25;

    private final class Drive extends SubsystemBase {
        /** Where it really is, and where it thinks it is. */
        Pose2d real = new Pose2d(3, 2, new Rotation2d()), guess = real;
        /** Real speed along the field. */
        double vx, vy, w;
        final ArrayDeque<double[]> late = new ArrayDeque<>();
        double[] told = {0, 0, 0};

        void tell(ChassisSpeeds s) { late.add(new double[] {Timer.getFPGATimestamp() + LATE, s.vxMetersPerSecond, s.vyMetersPerSecond, s.omegaRadiansPerSecond}); }
        ChassisSpeeds felt() { return ChassisSpeeds.fromFieldRelativeSpeeds(vx / REAL_WHEEL, vy / REAL_WHEEL, w / REAL_WHEEL, real.getRotation()); }
        void step(double dt) {
            while (!late.isEmpty() && late.peek()[0] <= Timer.getFPGATimestamp()) { double[] t = late.poll(); told = new double[] {t[1], t[2], t[3]}; }
            double ax = (told[0] * REAL_WHEEL - vx) / 0.03, ay = (told[1] * REAL_WHEEL - vy) / 0.03, a = Math.hypot(ax, ay), v = Math.hypot(vx, vy);
            double most = ax * vx + ay * vy > 0 ? Math.min(ACCEL, ACCEL * 3 * Math.max(0, 1 - v / TOP)) : ACCEL, k = a > most ? most / a : 1;
            vx += ax * k * dt; vy += ay * k * dt;
            w += Math.max(-SPIN, Math.min(SPIN, (Math.max(-TOP / 0.368, Math.min(TOP / 0.368, told[2] * REAL_WHEEL)) - w) / 0.03)) * dt;
            Pose2d next = new Pose2d(real.getX() + vx * dt, real.getY() + vy * dt, real.getRotation().plus(new Rotation2d(w * dt)));
            if (blocked != null && next.getTranslation().getDistance(blocked) < 0.9) vx = vy = 0; else real = next;
            guess = new Pose2d(guess.getX() + vx / REAL_WHEEL * dt, guess.getY() + vy / REAL_WHEEL * dt, real.getRotation());
        }
    }

    private final Drive drive = new Drive();
    private final Random rnd = new Random(1);
    private final StealthyPlot plot;
    private final List<Command> todo = new ArrayList<>();
    private final Model.Project project;
    private Translation2d blocked;
    private Command now;
    private double next = 6, last = Timer.getFPGATimestamp(), began;
    private int runs, loops;

    public DemoRobot() {
        try { project = Model.read(Files.readString(Filesystem.getDeployDirectory().toPath().resolve("stealthyplot/project.json"))); }
        catch (IOException e) { throw new IllegalStateException("No autos to run", e); }
        DriverStation.silenceJoystickConnectionWarning(true);
        plot = new StealthyPlot(() -> drive.guess, drive::felt, drive::tell, p -> { drive.guess = p; drive.real = new Pose2d(p.getX() + 0.06, p.getY() - 0.04, p.getRotation()); }, drive);
        plot.action("Shoot", in -> Commands.waitSeconds(1.6));
        plot.action("Intake", in -> Commands.idle());
        plot.action("Spin up shooter", in -> Commands.none());
        plot.condition("Has fuel", () -> runs % 2 == 0);
        plot.publishChooser();
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
    }

    @Override public void robotPeriodic() {
        double t = Timer.getFPGATimestamp();
        drive.step(Math.min(0.1, t - last));
        last = t;
        double v = Math.hypot(drive.vx, drive.vy);
        RoboRioSim.setVInVoltage(12.6 - 0.35 * v + rnd.nextGaussian() * 0.03);
        if (++loops % 3 == 0) {
            boolean wrong = rnd.nextInt(15) == 0;
            Pose2d saw = new Pose2d(drive.real.getX() + rnd.nextGaussian() * 0.02 + (wrong ? 2.5 : 0), drive.real.getY() + rnd.nextGaussian() * 0.02, drive.real.getRotation());
            plot.sawTags(wrong ? new int[] {9} : new int[] {9, 10});
            plot.addTagReading(saw, Timer.getFPGATimestamp() - 0.02, wrong ? 1 : 2, 3, 0.05, false, (p, at, s) -> drive.guess = new Pose2d(drive.guess.getX() + (p.getX() - drive.guess.getX()) * 0.15, drive.guess.getY() + (p.getY() - drive.guess.getY()) * 0.15, drive.guess.getRotation()));
        }
        CommandScheduler.getInstance().run();
        play();
        DriverStationSim.notifyNewData();
    }

    /** Sets the robot down a few centimeters from its start. */
    private void place(Model.Pose s, boolean red) {
        double l = project.field().length(), w = project.field().width(), x = s.x() + 0.05, y = s.y() + 0.03, h = s.h();
        if (red) { x = l - x; if (project.field().rotated()) { y = w - y; h += Math.PI; } else h = Math.PI - h; }
        drive.real = drive.guess = new Pose2d(x, y, new Rotation2d(h));
        drive.vx = drive.vy = drive.w = 0;
    }

    /** Presses the buttons a drive team would. */
    private void play() {
        double t = Timer.getFPGATimestamp();
        if (now != null) {
            // The field ends an auto on time, whether it is done or not.
            if (now.isScheduled() && t - began < 20) return;
            now.cancel();
            System.out.println("Finished " + now.getName());
            now = null;
            blocked = null;
            next = t + (runs < Measure.Test.values().length ? 1 : 4);
            DriverStationSim.setEnabled(false);
            drive.tell(new ChassisSpeeds());
        } else if (t > next) {
            if (todo.isEmpty()) {
                if (runs == 0) for (Measure.Test z : Measure.Test.values()) todo.add(plot.measure(z));
                for (String n : plot.names()) todo.add(plot.auto(n));
            }
            int run = runs - Measure.Test.values().length;
            boolean measuring = run < 0, red = run / Math.max(1, plot.names().size()) % 2 == 1;
            if (measuring) drive.real = drive.guess = new Pose2d(3, 4, new Rotation2d());
            else {
                List<Model.Auto> autos = project.autos().stream().filter(a -> !a.block()).toList();
                place(autos.get(run % autos.size()).start(), red);
            }
            if (run == 0) blocked = new Translation2d(5.6, 0.75);
            DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            runs++;
            now = todo.remove(0);
            began = t;
            System.out.println("Running " + now.getName() + (measuring ? "" : red ? " on red" : " on blue"));
            CommandScheduler.getInstance().schedule(now);
        }
    }
}
