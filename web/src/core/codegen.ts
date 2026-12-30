import type { Action, Condition, Project } from './types.ts'

const str = (s: string) => JSON.stringify(s)
const ident = (s: string, used: Set<string>) => {
  const w = s.replace(/[^A-Za-z0-9 ]/g, ' ').trim().split(/\s+/).filter(Boolean)
  let id = w.map((x, i) => (i ? x[0].toUpperCase() + x.slice(1) : x[0].toLowerCase() + x.slice(1))).join('') || 'item'
  if (/^\d/.test(id)) id = 'a' + id
  let out = id, n = 2
  while (used.has(out)) out = id + n++
  used.add(out)
  return out
}
const block = (code: string, pad: string) => code.trim() ? code.trim().split('\n').map((l) => pad + l.trimEnd()).join('\n') + '\n' : ''

/** PlotActions.java: everything that was set up in the GUI, as ordinary robot code. */
export function generateActions(p: Project): string {
  const y27 = p.robot.wpilibYear === 2027
  const cmd = y27 ? 'org.wpilib.command2' : 'edu.wpi.first.wpilibj2.command'
  const used = new Set<string>(['plot', 'robot', 'functions', 'in']), imports = new Set<string>(), fields: string[] = [], body: string[] = []
  let usesFunctions = false, timed = false
  const motors = new Map<number, string>()

  const action = (a: Action) => {
    if (a.kind === 'function' && a.fn) {
      const get = { number: 'number', int: 'integer', boolean: 'flag', text: 'text' }
      const args = a.fn.params.map((q, i) => `${q.java === 'float' ? '(float) ' : ''}in.${get[q.type]}(${i})`).join(', ')
      if (a.fn.call.startsWith('functions.')) usesFunctions = true
      if (a.fn.returns === 'command') body.push(`        plot.action(${str(a.name)}, in -> ${a.fn.call}(${args}));`)
      else { imports.add(`${cmd}.Commands`); body.push(`        plot.action(${str(a.name)}, in -> Commands.runOnce(() -> ${a.fn.call}(${args})));`) }
      return
    }
    if (a.kind === 'motor' && a.motor) {
      const m = a.motor
      imports.add('com.ctre.phoenix6.hardware.TalonFX'); imports.add(`${cmd}.Commands`)
      let name = motors.get(m.canId)
      if (!name) {
        name = ident(`${a.name} motor`, used); motors.set(m.canId, name)
        imports.add(`${cmd}.Subsystem`)
        // Owning the motor makes a new action on it stop the old one first.
        fields.push(`    private static final TalonFX ${name} = new TalonFX(${Math.round(m.canId)});`, `    private static final Subsystem ${name}Owner = new Subsystem() {};`)
      }
      let set = `${name}.set(${m.value / 100})`
      if (m.mode === 'rps') {
        imports.add('com.ctre.phoenix6.controls.VelocityVoltage'); imports.add('com.ctre.phoenix6.configs.Slot0Configs')
        const gains = `        ${name}.getConfigurator().apply(new Slot0Configs().withKV(0.12).withKP(0.11)); // starting gains, tune these`
        if (!body.includes(gains)) body.unshift(gains)
        set = `${name}.setControl(new VelocityVoltage(${m.value}))`
      }
      body.push(m.stopAtEnd
        ? `        plot.action(${str(a.name)}, in -> upTo(${a.seconds}, in, Commands.startEnd(() -> ${set}, () -> ${name}.stopMotor(), ${name}Owner)));`
        : `        plot.action(${str(a.name)}, in -> Commands.runOnce(() -> ${set}, ${name}Owner).andThen(Commands.waitSeconds(${a.seconds})));`)
      if (m.stopAtEnd) { timed = true; imports.add(`${cmd}.Command`); imports.add('stealthyplot.core.Inputs') }
      return
    }
    if (a.kind === 'code' && a.code) {
      const c = a.code, pad = '                '
      imports.add(`${cmd}.FunctionalCommand`)
      c.imports.split('\n').map((l) => l.trim().replace(/^import\s+/, '').replace(/;$/, '')).filter(Boolean).forEach((l) => imports.add(l))
      body.push(`        plot.action(${str(a.name)}, in -> new FunctionalCommand(
            () -> {
${block(c.start, pad)}            },
            () -> {
${block(c.loop, pad)}            },
            interrupted -> {
${block(c.end, pad)}            },
            () -> ${c.done.trim().replace(/;$/, '') || 'true'}));`)
    }
  }
  const condition = (c: Condition) => {
    if (c.kind === 'dio' && c.dio) {
      body.push(`        plot.condition(${str(c.name)}, ${c.dio.inverted ? '() -> !' : ''}plot.sensor(${Math.round(c.dio.channel)})${c.dio.inverted ? '.getAsBoolean()' : ''});`)
    } else if (c.kind === 'function' && c.fn) { if (c.fn.call.startsWith('functions.')) usesFunctions = true; body.push(`        plot.condition(${str(c.name)}, () -> ${c.fn.call}());`) }
    else if (c.kind === 'code') body.push(`        plot.condition(${str(c.name)}, () -> ${(c.code ?? '').trim().replace(/;$/, '') || 'false'});`)
  }
  p.actions.forEach(action); p.conditions.forEach(condition)
  imports.add('stealthyplot.StealthyPlot')
  return `// Written by StealthyPlot. Changes here are overwritten: edit actions in the planner.
package ${p.robot.teamPackage};

${[...imports].sort().map((i) => `import ${i};`).join('\n')}

public final class PlotActions {
${fields.join('\n')}${fields.length ? '\n\n' : ''}    private PlotActions() {}
${timed ? `
    /** Runs for a set time, or for as long as the plan holds it. */
    private static Command upTo(double seconds, Inputs in, Command c) { return in.held() ? c : c.withTimeout(seconds); }
` : ''}
    /** Pasted code can use {@code robot} to reach subsystems, for example robot.drivetrain. */
    public static void register(StealthyPlot plot, RobotContainer robot) {
${usesFunctions ? '        AutoFunctions functions = new AutoFunctions(robot);\n' : ''}${body.join('\n')}
    }
}
`
}

/** PlotSensors.java: lets the robot feel when it is stuck. Does nothing unless it is a CTRE swerve. */
export function generateSensors(p: Project): string {
  const y27 = p.robot.wpilibYear === 2027
  if (!p.robot.ctre) return `// Written by StealthyPlot. Changes here are overwritten.
package ${p.robot.teamPackage};

import stealthyplot.StealthyPlot;

/** Turned off in the planner: this robot isn't a CTRE swerve. Only here so existing calls still build. */
public final class PlotSensors {
    private PlotSensors() {}

    public static void add(StealthyPlot plot, Object drivetrain) {}
}
`
  return `// Written by StealthyPlot. Changes here are overwritten.
package ${p.robot.teamPackage};

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import ${y27 ? 'org.wpilib' : 'edu.wpi.first'}.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import stealthyplot.StealthyPlot;

/** Compares how hard the drive motors push with what the Pigeon feels, to notice spinning wheels. */
public final class PlotSensors {
    private static final Translation2d UNKNOWN = new Translation2d(Double.NaN, Double.NaN);

    private PlotSensors() {}

    public static void add(StealthyPlot plot, SwerveDrivetrain<?, ?, ?> drivetrain) {
        if (Utils.isSimulation()) return; // the simulated Pigeon feels nothing
        Pigeon2 imu = drivetrain.getPigeon2();
        var ax = imu.getAccelerationX();
        var ay = imu.getAccelerationY();
        var gx = imu.getGravityVectorX();
        var gy = imu.getGravityVectorY();
        List<BaseStatusSignal> all = new ArrayList<>(List.of(ax, ay, gx, gy));
        for (var m : drivetrain.getModules()) { all.add(m.getDriveMotor().getTorqueCurrent()); all.add(m.getDriveMotor().getMotorKT()); }
        BaseStatusSignal[] signals = all.toArray(new BaseStatusSignal[0]);
        BaseStatusSignal.setUpdateFrequencyForAll(100, ax, ay, gx, gy);
        for (var m : drivetrain.getModules()) { m.getDriveMotor().getTorqueCurrent().setUpdateFrequency(100); m.getDriveMotor().getMotorKT().setUpdateFrequency(4); }
        plot.useForces(
            () -> BaseStatusSignal.refreshAll(signals).isOK()
                ? new Translation2d(ax.getValueAsDouble() - gx.getValueAsDouble(), ay.getValueAsDouble() - gy.getValueAsDouble()) : UNKNOWN,
            () -> {
                Translation2d sum = new Translation2d();
                for (int i = 0; i < drivetrain.getModules().length; i++)
                    sum = sum.plus(new Translation2d(signals[4 + 2 * i].getValueAsDouble() * signals[5 + 2 * i].getValueAsDouble(), drivetrain.getModule(i).getCurrentState().angle));
                return sum.div(drivetrain.getModules().length);
            });
    }
}
`
}

const num = (x: number) => String(+x.toFixed(4))
/** PlotCameras.java: connects every camera to the drivetrain's position. PhotonLib is only mentioned if a camera needs it. */
export function generateCameras(p: Project): string {
  const y27 = p.robot.wpilibYear === 2027, geo = `${y27 ? 'org.wpilib' : 'edu.wpi.first'}.math.geometry`
  const photon = p.robot.cameras.some((c) => c.kind === 'photonvision'), center = p.field.origin === 'center'
  const lines = p.robot.cameras.map((c) => c.kind === 'photonvision'
    ? `        photonVision(plot, ${str(c.name)}, new Transform3d(new Translation3d(${num(c.x)}, ${num(c.y)}, ${num(c.z)}), new Rotation3d(0, ${num(-c.pitch)}, ${num(c.yaw)})), drivetrain);`
    : c.kind === 'custom' ? `        // ${str(c.name)} is read by your own code, which calls plot.addPosition.` : `        plot.addLimelight(${str(c.name)}, drivetrain);`)
  const imports = photon ? [
    ...(y27 ? ['org.wpilib.fields.Field', 'org.wpilib.fields.Fields'] : ['edu.wpi.first.apriltag.AprilTagFieldLayout', 'edu.wpi.first.apriltag.AprilTagFields']),
    ...(center ? [`${geo}.Pose2d`] : []), `${geo}.Rotation3d`, `${geo}.Transform3d`, `${geo}.Translation3d`,
    y27 ? 'org.wpilib.driverstation.RobotState' : 'edu.wpi.first.wpilibj.RobotState',
    'org.photonvision.PhotonCamera', 'org.photonvision.PhotonPoseEstimator', 'stealthyplot.StealthyPlot'].sort() : ['stealthyplot.StealthyPlot']
  return `// Written by StealthyPlot. Changes here are overwritten.
package ${p.robot.teamPackage};

${imports.map((i) => `import ${i};`).join('\n')}

/** Sends what the cameras see to the drivetrain. Set the cameras up in the planner's Robot screen. */
public final class PlotCameras {
    private PlotCameras() {}

    public static void add(StealthyPlot plot, StealthyPlot.VisionSink drivetrain) {
        plot.sendPositionsTo(drivetrain);
${lines.length ? lines.join('\n') + '\n' : ''}    }
${photon ? `
    private static void photonVision(StealthyPlot plot, String name, Transform3d robotToCamera, StealthyPlot.VisionSink drivetrain) {
        PhotonCamera camera = new PhotonCamera(name);
        PhotonPoseEstimator estimator = new PhotonPoseEstimator(${y27 ? 'Field.loadField(Fields.DEFAULT_FIELD)' : 'AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)'}, robotToCamera);
        plot.eachLoop(() -> {
            for (var result : camera.getAllUnreadResults()) {
                var several = estimator.estimateCoprocMultiTagPose(result);
                var found = several.isPresent() ? several : estimator.estimateLowestAmbiguityPose(result);
                if (found.isEmpty()) continue;
                double distance = 0, ambiguity = 0;
                int seen = 0;
                for (var tag : result.getTargets()) if (tag.getFiducialId() > 0) plot.sawTags(tag.getFiducialId());
                for (var tag : found.get().targetsUsed) {
                    if (tag.getFiducialId() < 1) continue;
                    seen++;
                    distance += tag.getBestCameraToTarget().getTranslation().getNorm();
                    ambiguity = tag.getPoseAmbiguity();
                }
                if (seen == 0) continue;
                distance /= seen;
                int tags = several.isPresent() ? result.getMultiTagResult().get().fiducialIDsUsed.size() : 1;
                if (tags > 1) ambiguity = 0;
                // Until the match starts, tags also set the heading. After that the gyro is better at it.
                boolean heading = !RobotState.isEnabled() && (tags > 1 || (ambiguity < 0.2 && distance < 3));
                var at = found.get().estimatedPose.toPose2d();
${center ? `                // This field is measured from its middle, and StealthyPlot counts from the blue corner.
                at = new Pose2d(at.getX() + ${num(p.field.length / 2)}, at.getY() + ${num(p.field.width / 2)}, at.getRotation());
` : ''}                plot.addTagReading(at, found.get().timestampSeconds, tags, distance, ambiguity, heading, drivetrain);
            }
        });
    }
` : ''}}
`
}

export function setupSnippet(p: Project): string {
  const own = p.robot.cameras.filter((c) => c.kind === 'custom').map((c) => `
// Your own code for ${str(c.name)}, each time it has a new position
    plot.addPosition(where, when, howSure); // howSure is how many meters it may be off
    plot.sawTags(5, 6); // the tags it sees right now, for "cameras see a tag" decisions
`).join('')
  return `// 1. Imports at the top of RobotContainer.java
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import stealthyplot.StealthyPlot;

// 2. A field, below "drivetrain"
private final SwerveRequest.ApplyFieldSpeeds plotDrive = new SwerveRequest.ApplyFieldSpeeds()
    .withDriveRequestType(DriveRequestType.Velocity);
public final StealthyPlot plot = new StealthyPlot(
    () -> drivetrain.getState().Pose,
    () -> drivetrain.getState().Speeds,
    speeds -> drivetrain.setControl(plotDrive.withSpeeds(speeds)),
    drivetrain::resetPose,
    drivetrain);

// 3. In the constructor
    PlotActions.register(plot, this);
${p.robot.ctre ? '    PlotSensors.add(plot, drivetrain);\n' : ''}    PlotCameras.add(plot, drivetrain::addVisionMeasurement);
    plot.publishChooser();

// 4. Replace getAutonomousCommand()
public Command getAutonomousCommand() {
    return plot.selected();
}
${own}`
}
