import assert from 'node:assert/strict'
import { test } from 'node:test'
import { sampleProject } from '../src/core/field.ts'
import { allSteps, simulate } from '../src/core/flow.ts'
import { importPaths, looksImportable } from '../src/core/importers.ts'
import { planDrive, wrap } from '../src/core/path.ts'
import type { DriveStep, TogetherStep, XY } from '../src/core/types.ts'

// Small files in each planner's own format, written by hand.
const p = sampleProject()
const f = (name: string, d: unknown) => ({ name, text: JSON.stringify(d) })
const near = (a: number, b: number, tol: number, what: string) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} should be ${b}`)
const drives = (steps: Parameters<typeof allSteps>[0]) => allSteps(steps).filter((s): s is DriveStep => s.type === 'drive')
const at = (x: number, y: number) => ({ x, y })
const plan = (a: { start: { x: number; y: number; h: number } }, d: DriveStep) => planDrive({ ...a.start, speed: 0, dir: 0 }, d, p.robot, p.field)
const closest = (tr: ReturnType<typeof plan>, q: XY) => { let b = 0; for (let i = 0; i < tr.n; i++) if (Math.hypot(tr.x[i] - q.x, tr.y[i] - q.y) < Math.hypot(tr.x[b] - q.x, tr.y[b] - q.y)) b = i; return { i: b, d: Math.hypot(tr.x[b] - q.x, tr.y[b] - q.y), share: tr.s[b] / tr.length } }

const ppPath = (extra = {}) => ({
  version: '2025.0', waypoints: [
    { anchor: at(2, 2), prevControl: null, nextControl: at(3, 2), isLocked: false, linkedName: null },
    { anchor: at(5, 3), prevControl: at(4, 2.5), nextControl: at(6, 3.5), isLocked: false, linkedName: null },
    { anchor: at(8, 6), prevControl: at(8, 5), nextControl: null, isLocked: false, linkedName: null }],
  rotationTargets: [{ waypointRelativePos: 0.5, rotationDegrees: 90 }, { waypointRelativePos: 1, rotationDegrees: 45 }],
  constraintZones: [{ name: 'slow', minWaypointRelativePos: 1, maxWaypointRelativePos: 1.5, constraints: { maxVelocity: 1, maxAcceleration: 2, maxAngularVelocity: 540, unlimited: false } }],
  pointTowardsZones: [], eventMarkers: [
    { name: '', waypointRelativePos: 0.4, endWaypointRelativePos: 1.2, command: { type: 'parallel', data: { commands: [{ type: 'named', data: { name: 'intake' } }] } } },
    { name: 'ArmUp', waypointRelativePos: 1.5, endWaypointRelativePos: null, command: null }],
  globalConstraints: { maxVelocity: 3, maxAcceleration: 3, maxAngularVelocity: 540, maxAngularAcceleration: 720, nominalVoltage: 12, unlimited: false },
  goalEndState: { velocity: 0, rotation: 180 }, reversed: false, folder: null, idealStartingState: { velocity: 0, rotation: 30 }, useDefaultConstraints: false, ...extra,
})
const cubic = (a: XY, b: XY, c: XY, d: XY, t: number) => { const u = 1 - t, g = (k: 'x' | 'y') => u ** 3 * a[k] + 3 * u * u * t * b[k] + 3 * u * t * t * c[k] + t ** 3 * d[k]; return at(g('x'), g('y')) }

test('PathPlanner: a path keeps its exact shape, headings, limits and events', () => {
  const r = importPaths([f('deploy/pathplanner/paths/Left.path', ppPath())], p), a = r.autos[0], d = drives(a.steps)[0], tr = plan(a, d)
  assert.equal(a.name, 'Left')
  near(a.start.h, Math.PI / 6, 1e-9, 'start heading')
  for (let t = 0; t <= 1; t += 0.1) {
    assert.ok(closest(tr, cubic(at(2, 2), at(3, 2), at(4, 2.5), at(5, 3), t)).d < 0.03)
    assert.ok(closest(tr, cubic(at(5, 3), at(6, 3.5), at(8, 5), at(8, 6), t)).d < 0.03)
  }
  const half = closest(tr, cubic(at(2, 2), at(3, 2), at(4, 2.5), at(5, 3), 0.5))
  near(wrap(tr.h[half.i] - Math.PI / 2), 0, 0.03, 'heading halfway')
  near(Math.abs(wrap(tr.h[tr.n - 1])), Math.PI, 1e-6, 'last heading')
  assert.equal(d.maxSpeed, 3)
  near(d.zones[0].from, closest(tr, at(5, 3)).share, 0.01, 'zone start')
  assert.equal(d.zones[0].maxSpin, null, "PathPlanner's usual turn limit isn't worth a zone")
  // "intake" is the project's own Intake action; ArmUp is new
  assert.equal(d.events[0].action, p.actions.find((q) => q.name === 'Intake')!.id)
  assert.ok(d.events[0].to! > d.events[0].at)
  assert.equal(r.actions.length, 1)
  assert.equal(r.actions[0].fn!.call, 'functions.armUp')
  near(d.events[1].at, closest(tr, cubic(at(5, 3), at(6, 3.5), at(8, 5), at(8, 6), 0.5)).share, 0.01, 'marker')
})
test('PathPlanner: point-towards zones, whole and partial', () => {
  const spot = { fieldPosition: at(4.6, 4), rotationOffset: 180, name: 'hub' }
  const whole = drives(importPaths([f('A.path', ppPath({ rotationTargets: [], pointTowardsZones: [{ ...spot, minWaypointRelativePos: 0, maxWaypointRelativePos: 2 }] }))], p).autos[0].steps)[0]
  near(whole.aim!.offset, Math.PI, 1e-9, 'offset')
  const r = importPaths([f('A.path', ppPath({ rotationTargets: [], pointTowardsZones: [{ ...spot, minWaypointRelativePos: 0.2, maxWaypointRelativePos: 1 }] }))], p).autos[0], d = drives(r.steps)[0], tr = plan(r, d)
  assert.equal(d.aim, null)
  for (let t = 0.2; t <= 1; t += 0.1) { const i = closest(tr, cubic(at(2, 2), at(3, 2), at(4, 2.5), at(5, 3), t)).i; near(wrap(tr.h[i] - Math.atan2(4 - tr.y[i], 4.6 - tr.x[i]) - Math.PI), 0, 0.15, `facing the spot at ${t.toFixed(1)}`) }
})
test('PathPlanner: an auto becomes steps, and says what is missing', () => {
  const named = (name: string) => ({ type: 'named', data: { name } }), path = (pathName: string) => ({ type: 'path', data: { pathName } })
  const second = ppPath({ waypoints: [{ anchor: at(8, 6), prevControl: null, nextControl: at(8, 7) }, { anchor: at(6, 7), prevControl: at(7, 7), nextControl: null }], rotationTargets: [], constraintZones: [], eventMarkers: [] })
  const files = [f('Left.path', ppPath()), f('Back.path', second), f('Alone.path', second), f('Two piece.auto', { version: '2025.0', command: { type: 'sequential', data: { commands: [named('Shoot'), path('Left'), { type: 'deadline', data: { commands: [path('Back'), named('Intake')] } }, { type: 'wait', data: { waitTime: 0.7 } }, path('Gone')] } }, resetOdom: true, folder: null, choreoAuto: false }), f('settings.json', { robotWidth: 0.9, robotLength: 0.8, robotMass: 55, maxDriveSpeed: 5, defaultMaxVel: 3, defaultMaxAccel: 3 })]
  const r = importPaths(files, p), a = r.autos.find((q) => q.name === 'Two piece')!
  assert.deepEqual(r.autos.map((q) => q.name), ['Two piece', 'Alone'])
  assert.deepEqual(a.steps.map((s) => s.type), ['action', 'drive', 'together', 'wait'])
  assert.deepEqual(a.start, { x: 2, y: 2, h: Math.PI / 6 })
  assert.equal(drives(a.steps)[1].points.length, 1, 'the second path starts where the first ended')
  assert.equal((a.steps[2] as TogetherStep).until, 'first')
  assert.ok(r.notes.some((n) => n.includes('Gone')))
  assert.deepEqual(r.robot, { length: 0.8, width: 0.9, mass: 55, topSpeed: 5 })
  const run = simulate({ ...p, autos: r.autos }, a, new Map())
  assert.ok(run.time > 3 && run.time < 15, `the intake doesn't stretch the auto (${run.time})`)
})

const samples = (stop = false) => Array.from({ length: 101 }, (_, i) => {
  // Half a circle of radius 2, from (3, 2) to (3, 6)
  const u = i / 100, q = stop ? (u < 0.5 ? 0.5 * smooth(u * 2) : 0.5 + 0.5 * smooth(u * 2 - 1)) : smooth(u), v = stop ? 6 * ((u * 2) % 1) * (1 - ((u * 2) % 1)) : 6 * u * (1 - u), a = -Math.PI / 2 + Math.PI * q
  return { t: u * 3, x: 3 + 2 * Math.cos(a), y: 4 + 2 * Math.sin(a), heading: q * 1.5, vx: -Math.sin(a) * v, vy: Math.cos(a) * v, omega: 0 }
})
const smooth = (t: number) => t * t * (3 - 2 * t)
const traj = (extra = {}, stop = false) => ({
  name: 'Arc', version: 1, snapshot: { waypoints: [{ x: 3, y: 2, heading: 0 }, { x: 5, y: 4, heading: 0.75 }, { x: 3, y: 6, heading: 1.5 }], constraints: [{ from: 'first', to: null, data: { type: 'StopPoint', props: {} }, enabled: true }, { from: 0, to: 1, data: { type: 'MaxVelocity', props: { max: 1.5 } }, enabled: true }], targetDt: 0.05 },
  params: { waypoints: [], constraints: [] }, trajectory: { config: { mass: 60, gearing: 6, radius: 0.05, vmax: 600, bumper: { front: 0.42, side: 0.4, back: 0.44 } }, sampleType: 'Swerve', waypoints: [0, 1.5, 3], samples: samples(stop), splits: [0] },
  events: [{ name: 'go', from: { target: 1, targetTimestamp: 1.5, offset: { exp: '0 s', val: 0 } }, event: { type: 'named', data: { name: 'Intake' } } }], ...extra,
})
test('Choreo: the curve goes through the recorded samples', () => {
  const r = importPaths([f('Arc.traj', traj())], p), a = r.autos[0], d = drives(a.steps)[0], tr = plan(a, d)
  assert.equal(a.steps.length, 1)
  assert.ok(d.points.length <= 6, `${d.points.length} points`)
  for (const s of samples()) { const c = closest(tr, s); assert.ok(c.d < 0.06, `${c.d} m off`); near(wrap(tr.h[c.i] - s.heading), 0, 0.2, 'heading') }
  near(d.events[0].at, 0.5, 0.01, 'event')
  near(d.zones[0].to, 0.5, 0.01, 'zone')
  near(r.robot.topSpeed!, 5, 1e-9, 'top speed'); near(r.robot.length!, 0.86, 1e-9, 'length'); near(r.robot.width!, 0.8, 1e-9, 'width')
})
test('Choreo: stops and splits become separate drives, and autos can pick one', () => {
  const r = importPaths([f('Arc.traj', traj({}, true))], p)
  assert.deepEqual(r.autos[0].steps.map((s) => s.type), ['drive', 'drive'])
  assert.equal(drives(r.autos[0].steps)[0].endSpeed, 0)
  const split = traj(); split.trajectory.splits = [0, 50]
  const two = importPaths([f('Arc.traj', split)], p).autos[0]
  assert.ok(drives(two.steps)[0].endSpeed > 1, 'keeps moving through a split')
  const auto = importPaths([f('Arc.traj', split), f('Second.auto', { command: { type: 'sequential', data: { commands: [{ type: 'path', data: { pathName: 'Arc.1' } }] } }, choreoAuto: true })], p)
  assert.equal(auto.autos.length, 1)
  near(auto.autos[0].start.x, 5, 0.01, 'starts halfway')
})
test('Choreo: a path that was never generated still opens', () => {
  const t = traj(); t.trajectory.samples = []
  const r = importPaths([f('Arc.traj', t)], p)
  assert.equal(drives(r.autos[0].steps)[0].points.length, 2)
  assert.ok(r.notes.some((n) => n.includes('never generated')))
})

test('BLine: straight legs, cut corners, headings, events and ranged limits', () => {
  const r = importPaths([f('Line.json', { path_elements: [
    { type: 'waypoint', translation_target: { x_meters: 2, y_meters: 2 }, rotation_target: { rotation_radians: 0.5 } },
    { type: 'rotation', rotation_radians: 1.2, t_ratio: 0.5 }, { type: 'event_trigger', t_ratio: 0.25, lib_key: 'Intake' },
    { type: 'translation', x_meters: 6, y_meters: 2, intermediate_handoff_radius_meters: 0.5 },
    { type: 'waypoint', translation_target: { x_meters: 6, y_meters: 6 }, rotation_target: { rotation_radians: 2 } }],
    constraints: { max_velocity_meters_per_sec: [{ value: 1.5, start_ordinal: 2, end_ordinal: 2 }] } }), f('config.json', { robot_length_meters: 0.7, robot_width_meters: 0.6 })], p)
  const a = r.autos[0], d = drives(a.steps)[0], tr = plan(a, d)
  assert.equal(a.start.h, 0.5)
  for (const q of [at(3, 2), at(5, 2), at(6, 3), at(6, 5)]) assert.ok(closest(tr, q).d < 0.04, 'on the straight parts')
  const corner = closest(tr, at(6, 2)).d
  assert.ok(corner > 0.1 && corner < 0.4, `cuts the corner by ${corner}`)
  near(tr.h[closest(tr, at(4, 2)).i], 1.2, 0.05, 'heading halfway along the first leg')
  near(d.events[0].at, closest(tr, at(3, 2)).share, 0.02, 'event')
  assert.ok(d.zones[0].from > 0.4 && d.zones[0].to === 1)
  assert.equal(d.zones[0].maxSpeed, 1.5)
  assert.deepEqual(r.robot, { length: 0.7, width: 0.6 })
})

test('one bad file does not stop the others, and nothing useful gives a clear error', () => {
  const r = importPaths([{ name: 'Broken.path', text: '{' }, f('Empty.path', { waypoints: [] }), f('Left.path', ppPath())], p)
  assert.deepEqual(r.autos.map((a) => a.name), ['Left'])
  assert.equal(r.notes.filter((n) => /Broken|Empty/.test(n)).length, 2)
  assert.throws(() => importPaths([f('package.json', { name: 'x' })], p), /No PathPlanner/)
  assert.equal(looksImportable('robot/build/x/Left.path'), false)
  assert.equal(looksImportable('robot/src/main/deploy/pathplanner/paths/Left.path'), true)
})
test('importing twice keeps names apart', () => {
  const one = importPaths([f('Left.path', ppPath())], p)
  assert.equal(importPaths([f('Left.path', ppPath())], { ...p, autos: [...p.autos, ...one.autos] }).autos[0].name, 'Left 2')
})
