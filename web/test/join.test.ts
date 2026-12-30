import test from 'node:test'
import assert from 'node:assert/strict'
import { sampleProject } from '../src/core/field.ts'
import { allRoutes, allSteps, plainSteps, simulate } from '../src/core/flow.ts'
import { findProblems } from '../src/core/checks.ts'
import { joinTargets } from '../src/core/join.ts'
import { uid, type Auto, type DriveStep, type IfStep, type RejoinStep, type Step } from '../src/core/types.ts'

const p = sampleProject(), auto = p.autos[0], fork = auto.steps.at(-1) as IfStep, back = fork.yes[0] as DriveStep, join = fork.no.at(-1) as RejoinStep
const shoot = fork.yes[1]
const drive = (name: string, x: number, y: number): DriveStep => ({ ...back, id: uid(), name, points: [{ id: uid(), x, y, h: null, in: null, out: null, speed: null, slack: 0, spot: null }], events: [], zones: [] })
const rejoin = (d: DriveStep, at: number): RejoinStep => ({ id: uid(), type: 'rejoin', drive: d.id, at })
const labels = (a: Auto, no = false) => simulate(p, a, new Map(allSteps(a.steps).filter((s) => s.type === 'if').map((s) => [s.id, !no]))).spans.filter((s) => s.track === 0).map((s) => s.label)
const flow = (steps: Step[]): Auto => ({ id: uid(), name: 't', start: { x: 3.4, y: 0.65, h: 0 }, steps })

test('the No side rejoins the Yes path, follows it exactly, and shoots', () => {
  const [yes, no] = allRoutes(p, auto).map((r) => r.run)
  assert.deepEqual(no.spans.filter((s) => s.track === 0).slice(-3).map((s) => s.label), ['Try deeper', 'Rejoin Back to shoot', 'Shoot'])
  const a = yes.spans.find((s) => s.stepId === back.id)!.tr!, b = no.spans.find((s) => s.stepId === join.id)!.tr!
  let worst = 0, slowest = 9
  for (let i = b.anchors[1]; i < b.n; i++) { let m = 9; for (let j = 0; j < a.n; j++) m = Math.min(m, Math.hypot(a.x[j] - b.x[i], a.y[j] - b.y[i])); worst = Math.max(worst, m) }
  for (let i = b.anchors[1] - 5; i < b.anchors[1] + 5; i++) slowest = Math.min(slowest, b.v[i])
  console.log(`  yes ${yes.time.toFixed(2)} s, no ${no.time.toFixed(2)} s, furthest from the shared path ${(worst * 1000).toFixed(0)} mm, ${slowest.toFixed(1)} m/s while joining`)
  assert.ok(worst < 0.03 && slowest > 1)
  assert.deepEqual(findProblems(p, auto, allRoutes(p, auto)).filter((q) => q.level === 'error'), [])
})
test('actions and zones past the spot stay put; earlier ones are left out', () => {
  const q = structuredClone(p), f = q.autos[0].steps.at(-1) as IfStep, d = f.yes[0] as DriveStep, r = f.no.at(-1) as RejoinStep
  d.events = [0.1, 0.8].map((at) => ({ id: uid(), action: q.actions[0].id, at, to: null })); d.events.push({ id: 'held', action: q.actions[0].id, at: 0.1, to: 0.6 })
  d.zones = [{ id: 'z', from: 0.2, to: 0.7, maxSpeed: 1, maxAccel: null, maxSpin: null }]
  const [yes, no] = allRoutes(q, q.autos[0]).map((x) => x.run), a = yes.spans.find((s) => s.stepId === d.id)!, b = no.spans.find((s) => s.stepId === r.id)!
  const spot = (s: typeof a, at: number) => { let i = 0; while (s.tr!.s[i] < at * s.tr!.length - 1e-9) i++; return [s.tr!.x[i], s.tr!.y[i]] }
  assert.equal(b.drive!.events.length, 2)
  const [m, n] = [spot(a, 0.8), spot(b, b.drive!.events[0].at)]
  assert.ok(Math.hypot(m[0] - n[0], m[1] - n[1]) < 0.08)
  assert.ok(b.drive!.zones[0].from > 0.05)
})
test('can join a drive after the decision, skipping what is between', () => {
  const x = drive('X', 6, 1), t = drive('T', 7.5, 2), a = flow([{ ...fork, id: uid(), yes: [], no: [drive('Deep', 7, 3), rejoin(t, 0.5)] }, x, t, shoot])
  assert.deepEqual(labels(a), ['X', 'T', 'Shoot'])
  assert.deepEqual(labels(a, true), ['Deep', 'Rejoin T', 'Shoot'])
})
test('"enough time" still measures only its own side', () => {
  const t = drive('T', 7.5, 2), slow: Step = { id: uid(), type: 'wait', seconds: 15 }
  const a = flow([{ id: 'f', type: 'if', check: { kind: 'canFinish', spare: 2 }, sim: true, yes: [drive('Short', 5.8, 0.65)], no: [rejoin(t, 0.5)] }, t, slow])
  assert.equal(simulate(p, a).decisions[0].result, true)
})
test('loops are refused, and still finish if a file has one', () => {
  const t = drive('T', 7.5, 2), u = drive('U', 6, 1), r1 = rejoin(u, 0.5), r2 = rejoin(t, 0.5)
  const a = flow([t, { ...fork, id: uid(), yes: [u, { ...fork, id: uid(), yes: [], no: [r2] }], no: [r1] }])
  assert.ok(!joinTargets(a.steps, r2.id).some((d) => d.id === t.id))
  const q = { ...p, autos: [a] }
  assert.ok(allSteps(plainSteps(q, a)).length < 100)
  assert.ok(findProblems(q, a, allRoutes(q, a)).some((x) => /no path to join/.test(x.text)))
})
test('several rejoins in one auto stay small and fast', () => {
  const steps: Step[] = []
  for (let i = 0; i < 4; i++) { const t = drive(`T${i}`, 6 + i / 2, 1); steps.push({ ...fork, id: uid(), yes: [], no: [drive('D', 6, 2), rejoin(t, 0.5)] }, t) }
  const a = flow(steps), t0 = performance.now(), n = allSteps(plainSteps(p, a)).length
  console.log(`  4 decisions become ${n} steps, ${(performance.now() - t0).toFixed(0)} ms`)
  assert.equal(allRoutes(p, a).length, 16)
})

for (const [what, check] of [['time left', { kind: 'timeLeft', seconds: 3 }], ['time left, never enough', { kind: 'timeLeft', seconds: 99 }], ['a tag it never sees', { kind: 'tag', tag: 99 }], ['enough time', { kind: 'canFinish', spare: 0.5 }], ['enough time, never', { kind: 'canFinish', spare: 19 }]] as const)
  test(`a rejoin keeps its steps, actions and zones when the choice is about ${what}`, () => {
    const a = structuredClone(auto), f = a.steps.at(-1) as IfStep, target = f.yes[0] as DriveStep
    f.check = { ...check }
    target.events = [{ id: 'e', action: p.actions[2].id, at: 0.6, to: null }]
    target.zones = [{ id: 'z', from: 0.5, to: 0.9, maxSpeed: 1, maxAccel: null, maxSpin: null }]
    const run = plainSteps(p, a).at(-1) as IfStep, last = run.no.slice(-2)
    assert.deepEqual(last.map((s) => s.type), ['drive', 'action'])
    assert.equal((last[0] as DriveStep).events.length, 1)
    assert.equal((last[0] as DriveStep).zones.length, 1)
    assert.ok(!findProblems(p, a, allRoutes(p, a)).some((q) => /rejoin/i.test(q.text)))
  })
test('a rejoin nothing leads to is reported, and so is a wall on a side the preview skips', () => {
  const a = structuredClone(auto)
  a.steps.unshift({ id: uid(), type: 'stop' })
  assert.ok(findProblems(p, a, allRoutes(p, a)).some((q) => /never be reached/.test(q.text)))
  const b = flow([{ id: uid(), type: 'if', check: { kind: 'tag', tag: 99 }, sim: true, yes: [drive('Into the hub', 4.6, 4)], no: [] }])
  assert.ok(findProblems(p, b, allRoutes(p, b)).some((q) => /hits a wall/.test(q.text)))
})
