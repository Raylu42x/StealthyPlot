import { generateActions, generateCameras, setupSnippet } from '../src/core/codegen.ts'
import { sampleProject as fullSample } from '../src/core/field.ts'
import test from 'node:test'
import assert from 'node:assert/strict'
import { addStubs, functionsTemplate, methodsOf, scanProject } from '../src/core/scan.ts'

const shooter = `package frc.robot.subsystems;
public class Shooter extends SubsystemBase {
  // public Command old() { }
  /** Spins up and fires. Takes a while. */
  public Command shoot(double rps, boolean feed) { if (feed) { return x("}{"); } return y; }
  public void stop() {}
  public boolean atSpeed() { return true; }
  public Command aimAt(Pose2d p) { return null; }
  private Command hidden() { return null; }
  @Override public void periodic() {}
  static class Inner { public void nope() {} }
}`
const rc = `package frc.robot;
public class RobotContainer {
  public final Shooter shooter = new Shooter();
  private final Shooter secret = new Shooter();
  private final CommandXboxController joystick = new CommandXboxController(0);
}`

test('finds usable functions and their inputs', () => {
  const m = methodsOf(shooter)
  assert.deepEqual(m.map((q) => q.name), ['shoot', 'stop', 'atSpeed'])
  assert.deepEqual(m[0].params.map((q) => [q.name, q.type]), [['rps', 'number'], ['feed', 'boolean']])
  assert.equal(m[0].about, 'Spins up and fires.')
})
test('offers subsystem functions reachable from RobotContainer, and AutoFunctions', () => {
  const own = functionsTemplate('frc.robot', 2026).replace(/\n}\n$/, '\n  public Command feed() { return null; }\n}\n')
  const f = scanProject(new Map([['frc/robot/RobotContainer.java', rc], ['frc/robot/subsystems/Shooter.java', shooter], ['frc/robot/AutoFunctions.java', own]]), 'frc.robot')
  assert.deepEqual(f.map((q) => q.ref.call), ['functions.feed', 'robot.shooter.shoot', 'robot.shooter.stop', 'robot.shooter.atSpeed'])
  assert.equal(f[1].name, 'Shooter: shoot')
})
test('stubs are only added, never changed, and only once', () => {
  const base = functionsTemplate('frc.robot', 2026)
  const need = [{ call: 'functions.spinUp', returns: 'command' as const, params: [{ name: 'rps', type: 'number' as const, java: 'double' }] }, { call: 'robot.shooter.shoot', returns: 'command' as const, params: [] }]
  const a = addStubs(base, need)
  assert.deepEqual(a.added, ['spinUp'])
  assert.ok(a.text.startsWith(base.slice(0, base.lastIndexOf('}'))))
  assert.deepEqual(methodsOf(a.text).map((m) => m.name), ['spinUp'])
  assert.equal(addStubs(a.text, need).text, a.text)
})

test('motors have one owner, held motors have no time limit, and sensors are shared', () => {
  const p = fullSample(), motor = (id: string, value: number) => ({ id, name: id, color: '#fff', kind: 'motor' as const, seconds: 2, motor: { canId: 20, mode: 'percent' as const, value, stopAtEnd: true } })
  p.actions.push(motor('In', 50), motor('Out', -50))
  p.conditions.push({ id: 'x', name: 'Full', kind: 'dio', dio: { channel: 0, inverted: true } }, { id: 'y', name: 'Empty', kind: 'dio', dio: { channel: 0, inverted: false } })
  const t = generateActions(p)
  assert.equal(t.match(/new TalonFX\(/g)!.length, 1)
  assert.equal(t.match(/inMotorOwner\)/g)!.length, 2)
  assert.match(t, /in\.held\(\) \? c : c\.withTimeout/)
  assert.match(t, /"Full", \(\) -> !plot\.sensor\(0\)\.getAsBoolean\(\)\)/)
  assert.match(t, /"Empty", plot\.sensor\(0\)\)/)
  assert.ok(!t.includes('DigitalInput'))
})

test('each camera type gets its own code, and PhotonLib is only needed when it is used', () => {
  const p = fullSample(), cam = p.robot.cameras[0]
  const plain = generateCameras(p)
  assert.match(plain, /plot\.addLimelight\("limelight", drivetrain\);/)
  assert.match(plain, /sendPositionsTo\(drivetrain\)/)
  assert.ok(!plain.includes('photon') && !plain.includes('apriltag'))
  p.robot.cameras = [{ ...cam, name: 'fro"nt', kind: 'photonvision', x: 0.2, y: -0.1, z: 0.6, pitch: Math.PI / 6, yaw: Math.PI }, { ...cam, name: 'mine', kind: 'custom' }]
  const t = generateCameras(p)
  // A camera tilted up has a negative pitch in WPILib.
  assert.ok(t.includes('photonVision(plot, "fro\\"nt", new Transform3d(new Translation3d(0.2, -0.1, 0.6), new Rotation3d(0, -0.5236, 3.1416)), drivetrain);'))
  assert.ok(!t.includes('addLimelight') && !t.includes('new Pose2d'))
  assert.match(setupSnippet(p), /Your own code for "mine"[\s\S]*plot\.addPosition\(where, when, howSure\)/)
  assert.ok(!setupSnippet(fullSample()).includes('addPosition'))
  p.robot.wpilibYear = 2027
  p.field.origin = 'center'
  const u = generateCameras(p)
  assert.ok(!u.includes('edu.wpi') && u.includes('Fields.DEFAULT_FIELD') && u.includes('at.getX() + 8.2705'))
})
test('no cameras still gives a file that builds', () => {
  const p = fullSample()
  p.robot.cameras = []
  assert.match(generateCameras(p), /sendPositionsTo\(drivetrain\);\n    \}\n\}/)
})
