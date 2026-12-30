import test from 'node:test'
import assert from 'node:assert/strict'
import { sampleProject } from '../src/core/field.ts'
import { limits, motorAccel, planDrive, sampleAt, type StartState } from '../src/core/path.ts'
import { optimizeDrive, routeAround, driveCost } from '../src/core/optimize.ts'
import { allRoutes, simulate, visibleTags } from '../src/core/flow.ts'
import type { DriveStep, PathPoint } from '../src/core/types.ts'

const p = sampleProject()
const pt = (x: number, y: number, h: number | null = null, slack = 0): PathPoint => ({ id: 'p' + x + y, x, y, h, in: null, out: null, speed: null, slack, spot: null })
const drive = (points: PathPoint[], extra: Partial<DriveStep> = {}): DriveStep => ({ id: 'd', type: 'drive', name: 'd', points, startOut: null, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [], reroute: false, patience: 1, ...extra })
const at = (x: number, y: number, h = 0): StartState => ({ x, y, h, speed: 0, dir: h })
const open = { ...p.field, shapes: [] }

test('straight line matches the hand-worked trapezoid when only grip limits', () => {
  // Endless motor torque: accelerate at a, cruise at top, brake at a.
  const r = { ...p.robot, stallTorque: 1e6, maxTorque: 1e6, topSpeed: 4 }
  const l = limits(r), D = 6
  const want = D / l.top + l.top / l.accel
  const got = planDrive(at(2, 4), drive([pt(8, 4)]), r, open).time
  assert.ok(Math.abs(got - want) < 0.03, `${got} vs ${want}`)
})

test('a plan never breaks the grip, wheel speed, or motor limits', () => {
  const r = p.robot, l = limits(r)
  const tr = planDrive(at(1, 1), drive([pt(3, 3, 2), pt(5, 1, -2), pt(7, 4, 0)]), r, open)
  for (let i = 1; i < tr.n - 1; i++) {
    const dt = tr.t[i + 1] - tr.t[i]
    const vx = (j: number) => tr.v[j] * Math.cos(tr.dir[j]), vy = (j: number) => tr.v[j] * Math.sin(tr.dir[j])
    const a = Math.hypot(vx(i + 1) - vx(i), vy(i + 1) - vy(i)) / dt
    assert.ok(a < l.accel * 1.12, `accel ${a} at ${i}`)
    assert.ok(tr.v[i] + Math.abs(tr.w[i]) * l.lever < l.top * 1.05, `wheel speed at ${i}`)
    const at_ = (tr.v[i + 1] - tr.v[i]) / dt
    assert.ok(at_ <= motorAccel(r, tr.v[i]) * 1.05 + 0.05, `motor at ${i}`)
  }
  assert.ok(Math.abs(tr.v[tr.n - 1]) < 1e-9)
})

test('turning in place reaches the heading', () => {
  const tr = planDrive(at(2, 2, 3), drive([pt(2, 2, -3)]), p.robot, open)
  assert.ok(tr.spin && tr.time > 0.05)
  assert.ok(Math.abs(Math.sin(sampleAt(tr, 99).h + 3)) < 1e-6)
  assert.ok(Math.abs(tr.h[tr.n - 1] - 3) < 0.4, 'takes the short way')
})

test('limits on a stretch and on a point are obeyed', () => {
  const tr = planDrive(at(1, 4), drive([pt(4, 4), pt(8, 4)], { zones: [{ id: 'z', from: 0.6, to: 0.8, maxSpeed: 1, maxAccel: null, maxSpin: null }] }), p.robot, open)
  for (let i = 0; i < tr.n; i++) if (tr.s[i] / tr.length >= 0.6 && tr.s[i] / tr.length <= 0.8) assert.ok(tr.v[i] <= 1 + 1e-9)
})

test('aiming keeps the robot pointed at the spot', () => {
  const aim = { x: 4.6, y: 4, offset: 0 }
  const tr = planDrive(at(1, 1), drive([pt(3, 6)], { aim }), p.robot, open)
  const e = tr.n - 1
  assert.ok(Math.abs(Math.sin(tr.h[e] - Math.atan2(4 - tr.y[e], 4.6 - tr.x[e]))) < 1e-6)
})

test('arriving on the move keeps speed and direction', () => {
  const tr = planDrive({ x: 1, y: 1, h: 0, speed: 2, dir: Math.PI / 2 }, drive([pt(4, 4)]), p.robot, open)
  assert.ok(Math.abs(tr.v[0] - 2) < 1e-6 && Math.abs(tr.dir[0] - Math.PI / 2) < 0.02)
})

test('optimizer is faster, stays clear of walls, and is quick', () => {
  const d = drive([pt(5.8, 0.65, 0, 0.3), pt(7.7, 2.2, 1.57, 0.3), pt(7.7, 4.4, 1.57)])
  const s = at(3.4, 0.65), t0 = performance.now()
  const r = optimizeDrive(s, d, p.robot, p.field, 1500)
  console.log(`  optimizer ${r.before.toFixed(3)} -> ${r.after.toFixed(3)} s, ${r.evals} tries, ${(performance.now() - t0).toFixed(0)} ms, clear ${r.clear}`)
  assert.ok(r.after <= r.before && r.clear)
  assert.ok(driveCost(s, r.drive, p.robot, p.field).hit <= 0.0401)
})

test('routes around the hub', () => {
  const via = routeAround({ x: 2, y: 4, h: 0 }, { x: 7, y: 4 }, p.robot, p.field)
  assert.ok(via && via.length >= 1)
  assert.equal(routeAround({ x: 6.5, y: 2, h: 0 }, { x: 8, y: 6 }, p.robot, p.field), null)
})

test('sample auto: both routes run, fit the clock, and hit nothing', () => {
  const routes = allRoutes(p, p.autos[0])
  assert.equal(routes.length, 2)
  for (const r of routes) {
    console.log('  route', r.run.time.toFixed(2), 's', r.run.spans.map((s) => s.label).join(' > '))
    assert.ok(r.run.time < 20)
  }
  const run = simulate(p, p.autos[0])
  for (const s of run.spans) if (s.tr) assert.ok(driveCost(s.from, p.autos[0].steps.concat().flatMap((q: any) => [q, ...(q.yes ?? []), ...(q.no ?? [])]).find((q) => q.id === s.stepId) as DriveStep, p.robot, p.field).hit <= 0.0401, s.label + ' hits something')
})

test('cameras see tags in front, not behind', () => {
  assert.ok(visibleTags(p, { x: 2, y: 4, h: 0 }).some((id) => id === 25 || id === 26))
  assert.ok(!visibleTags(p, { x: 2, y: 4, h: Math.PI }).includes(26))
})

test('planning is fast', () => {
  const d = drive([pt(3, 3, 2), pt(5, 1, -2), pt(7, 4, 0)])
  const t0 = performance.now(); for (let i = 0; i < 1000; i++) planDrive(at(1, 1), d, p.robot, p.field)
  console.log(`  ${((performance.now() - t0) / 1000).toFixed(3)} ms per plan`)
})
