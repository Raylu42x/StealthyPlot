import test from 'node:test'
import assert from 'node:assert/strict'
import { sampleProject } from '../src/core/field.ts'
import { allSteps, forRobot, linksOf, plainSteps, simulate } from '../src/core/flow.ts'
import { findProblems } from '../src/core/checks.ts'
import { chainWith, optimizeAuto } from '../src/core/optimize.ts'
import { wrap } from '../src/core/path.ts'
import { importPaths } from '../src/core/importers.ts'
import { uid, type Auto, type DriveStep, type PathPoint, type Step } from '../src/core/types.ts'

const p = sampleProject()
const pt = (x: number, y: number, h: number | null = null): PathPoint => ({ id: uid(), x, y, h, in: null, out: null, speed: null, slack: 0, spot: null })
const drive = (id: string, ...points: PathPoint[]): DriveStep => ({ id, type: 'drive', name: id, points, startOut: null, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [], reroute: true, patience: 1 })
const flow = (...steps: Step[]): Auto => ({ id: uid(), name: 't', start: { x: 6, y: 1.5, h: 0 }, steps })
const drives = (a: Auto, q = p) => simulate(q, a).spans.filter((s) => s.kind === 'drive')
const endSpeed = (a: Auto, i = 0, q = p) => { const t = drives(a, q)[i].tr!; return t.v[t.n - 1] }
const shoot: Step = { id: 's', type: 'action', action: p.actions[1].id, wait: true, timeout: null }
const A = () => drive('A', pt(7.8, 2.5, 0)), B = () => drive('B', pt(8.6, 4.6, 1.5)), D = () => drive('D', pt(10.5, 6, 0))

test('back-to-back drives run into each other', () => {
  const a = flow(A(), B(), D()), s = drives(a), halted = flow({ ...A(), halt: true }, { ...B(), halt: true }, D())
  const oneDrive = flow(drive('all', ...A().points, ...B().points, ...D().points))
  const t = simulate(p, a).time, stopping = simulate(p, halted).time, whole = simulate(p, oneDrive).time
  for (let i = 0; i < 2; i++) {
    const x = s[i].tr!, y = s[i + 1].tr!, e = x.n - 1
    assert.ok(Math.hypot(x.x[e] - y.x[0], x.y[e] - y.y[0]) < 1e-9 && Math.abs(wrap(x.dir[e] - y.dir[0])) < 1e-6, 'one smooth line')
    assert.ok(x.v[e] > 1.5 && Math.abs(x.v[e] - y.v[0]) < 0.05, `no jump in speed: ${x.v[e]} then ${y.v[0]}`)
  }
  assert.ok(Math.hypot(s[0].tr!.x.at(-1)! - 7.8, s[0].tr!.y.at(-1)! - 2.5) < 1e-9, 'still goes exactly through the point')
  console.log(`  three drives: ${stopping.toFixed(2)} s stopping, ${t.toFixed(2)} s joined, ${whole.toFixed(2)} s as one drive`)
  assert.ok(t < stopping - 0.5 && t < whole + 0.15)
  assert.equal(endSpeed(halted), 0)
})
test('anything in between still stops the robot', () => {
  const pause: Step = { id: 'w', type: 'wait', seconds: 0.1 }
  const ask: Step = { id: 'i', type: 'if', check: { kind: 'timeLeft', seconds: 1 }, sim: true, yes: [B()], no: [] }
  for (const mid of [shoot, { ...shoot, wait: false }, pause] as Step[]) assert.equal(endSpeed(flow(A(), mid, B())), 0)
  assert.equal(endSpeed(flow(A(), ask)), 0, 'a decision could go either way')
  assert.equal(endSpeed(flow(A())), 0)
  assert.equal(plainSteps(p, flow(A(), shoot)).length, 2)
})
test('stops when turning back on itself, since that is quicker', () => {
  const a = flow(A(), drive('back', pt(6, 1.5, 0)))
  assert.equal(endSpeed(a), 0)
  assert.equal(linksOf(p, a).get('A')!.speed, 0)
})
test('works out of a decision and into a block', () => {
  const a = flow({ id: 'i', type: 'if', check: { kind: 'timeLeft', seconds: 1 }, sim: true, yes: [A()], no: [drive('N', pt(7.5, 1.2, 0))] }, B())
  assert.ok(endSpeed(a) > 1)
  assert.deepEqual([...linksOf(p, a)].map(([k, v]) => [k, v.speed > 1]).sort(), [['A', true], ['N', true]])
  const q = structuredClone(p), block = { ...flow(B(), D()), id: 'blk', block: true }
  q.autos.push(block)
  assert.ok(endSpeed(flow(A(), { id: 'c', type: 'call', block: 'blk' }), 0, q) > 1)
})
test('a curve shaped by hand keeps its direction, and a set speed is left alone', () => {
  const a = A(); a.points[0].in = { x: -0.6, y: 0 }
  assert.ok(Math.abs(drives(flow(a, B()))[0].tr!.dir.at(-1)!) < 1e-6)
  assert.ok(Math.abs(endSpeed(flow({ ...A(), endSpeed: 0.7 }, B())) - 0.7) < 1e-9)
})
test('"make it faster" shapes joined drives together', () => {
  const raw = flow(A(), B(), D(), shoot, drive('E', pt(9, 4, 0))), before = simulate(p, raw).time
  assert.deepEqual(chainWith(p, raw, 'B')!.list.map((d) => d.id), ['A', 'B', 'D'])
  const r = optimizeAuto(p, raw, 400), after = simulate(p, r.auto).time
  console.log(`  joined and optimized: ${before.toFixed(2)} -> ${after.toFixed(2)} s`)
  assert.ok(after < before + 1e-6 && Math.abs(before - after - r.saved) < 0.03, `${before} ${after} ${r.saved}`)
  assert.ok(endSpeed(r.auto, 0) > 1.5 && endSpeed(r.auto, 1) > 1.5)
  assert.deepEqual(allSteps(r.auto.steps).map((s) => s.id), ['A', 'B', 'D', 's', 'E'])
  assert.deepEqual(findProblems(p, r.auto, []).filter((q) => q.level === 'error'), [])
})
test('drives made faster one at a time before still join', () => {
  const apart = optimizeAuto(p, flow({ ...A(), halt: true }, { ...B(), halt: true }, D()), 300).auto
  for (const s of apart.steps) delete (s as DriveStep).halt
  assert.ok(endSpeed(apart, 0) > 1 && endSpeed(apart, 1) > 1)
})
test('never joins through a wall', () => {
  const s = drives(flow(drive('up', pt(6, 6.8, 0)), drive('over', pt(3, 7.4, 0))))
  const a = { ...flow(drive('up', pt(6, 6.8, 0)), drive('over', pt(3, 7.4, 0))) }
  const one = findProblems(p, { ...a, steps: a.steps.map((q) => ({ ...q, halt: true }) as Step) }, []).filter((q) => q.text.includes('wall')).length
  assert.ok(findProblems(p, a, []).filter((q) => q.text.includes('wall')).length <= one && s.length === 2)
})
test('the robot gets the joined drives; the planner file keeps the originals', () => {
  const q = structuredClone(p); q.autos = [flow(A(), B()), flow(A(), shoot)]
  const r = forRobot(q).autos as (Auto & { run?: Step[] })[]
  assert.equal((r[0].steps[0] as DriveStep).endSpeed, 0)
  assert.ok((r[0].run![0] as DriveStep).endSpeed > 1)
  assert.equal(r[1].run, undefined)
})
test('an imported auto still stops where the original did', () => {
  const path = (x: number) => ({ waypoints: [{ anchor: { x, y: 2 }, nextControl: { x: x + 0.5, y: 2 } }, { anchor: { x: x + 2, y: 2 }, prevControl: { x: x + 1.5, y: 2 } }], goalEndState: { velocity: 0, rotation: 0 } })
  const step = (n: string) => ({ type: 'path', data: { pathName: n } })
  const r = importPaths([['paths/one.path', path(6)], ['paths/two.path', path(8)], ['autos/x.auto', { command: { type: 'sequential', data: { commands: [step('one'), step('two')] } } }]].map(([name, d]) => ({ name: name as string, text: JSON.stringify(d) })), p)
  assert.equal(endSpeed(r.autos[0]), 0)
  assert.equal((r.autos[0].steps[1] as DriveStep).halt, undefined)
})
