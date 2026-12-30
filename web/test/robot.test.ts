import test from 'node:test'
import assert from 'node:assert/strict'
import { sampleProject } from '../src/core/field.ts'
import { simulate } from '../src/core/flow.ts'
import { adjust, inUse, overshoot, readMeasured, type Measured } from '../src/core/measured.ts'
import { limits, motorAccel } from '../src/core/path.ts'
import { choicesOf, ignoredTags, readReplay, replayPose, replaySteps, type Replay } from '../src/core/replay.ts'
import { decode, hostsFor } from '../src/nt.ts'

test('reads every kind of value NetworkTables sends', () => {
  const s = (t: string) => [0xa0 | t.length, ...new TextEncoder().encode(t)]
  const f = (x: number) => { const b = new Uint8Array(9); b[0] = 0xcb; new DataView(b.buffer).setFloat64(1, x); return [...b] }
  const bytes = new Uint8Array([
    0x94, 5, 0xce, 0, 1, 0, 0, 17, 0x92, ...f(1.5), ...f(-2),
    0x94, 0xff, 0xcf, 0, 0, 0, 1, 0, 0, 0, 0, 2, 7,
    0x94, 6, 0, 4, 0xda, 0, 2, 0xc3, 0xa9,
    0x94, 7, 0xd1, 0xff, 0x00, 0, 0xc3, 0x82, ...s('a'), 0xc0, ...s('b'), 0xe0,
  ])
  assert.deepEqual(decode(bytes), [[5, 65536, 17, [1.5, -2]], [-1, 2 ** 32, 2, 7], [6, 0, 4, 'é'], [7, -256, 0, true], { a: null, b: -32 }])
  assert.throws(() => decode(new Uint8Array([0xa5, 0x61])))
})

test('finds the robot from a team number or an address', () => {
  assert.equal(hostsFor(' 4089 ')[0], '10.40.89.2')
  assert.equal(hostsFor('254')[0], '10.2.54.2')
  assert.equal(hostsFor('10021')[0], '10.100.21.2')
  assert.deepEqual(hostsFor('ws://robot.local:5810/'), ['robot.local'])
  assert.deepEqual(hostsFor(' '), [])
})

const replay = (over: Partial<Replay> = {}): Replay => {
  const t = Array.from({ length: 51 }, (_, i) => i / 10), none = t.map(() => null)
  return { version: 1, auto: 'a', name: 'A', when: 0, match: 'Q3', red: false, limit: 20, time: 5, volts: 11, t, x: t, y: t.map((q) => (q > 1 && q < 2 ? 0.4 : 0)), h: t.map(() => 3.1), v: t.map(() => 1),
    toX: t.map((q) => (q < 3 ? q : null)), toY: t.map((q) => (q < 3 ? 0 : null)), toH: none, tagX: none, tagY: none, tagOk: t.map((_, i) => (i % 10 ? null : i ? 1 : 0)),
    marks: [{ t: 0, kind: 'drive', text: 'Go', value: 2.5 }, { t: 0.5, kind: 'action', text: 'Spin', value: 1 }, { t: 1, kind: 'done', text: '', value: 1 }, { t: 3, kind: 'done', text: 'ran out of time', value: 0 }, { t: 3, kind: 'wait', text: 'Wait', value: 9 }], ...over }
}
test('a replay says what each step did', () => {
  const s = replaySteps(replay())
  assert.deepEqual(s.map((q) => [q.name, q.t0, q.t1, q.note]), [['Go', 0, 3, 'ran out of time'], ['Spin', 0.5, 1, ''], ['Wait', 3, 5, 'cut off']])
  assert.ok(Math.abs(s[0].off - 0.4) < 1e-9 && s[0].offAt > 1 && s[0].offAt < 2)
  assert.ok(Math.abs(ignoredTags(replay())! - 1 / 6) < 1e-9)
  const turning = replay({ h: replay().t.map((q) => (q < 1 ? 3.1 : -3.1)) })
  assert.ok(Math.abs(replayPose(turning, 0.95).h) > 3, 'turns the short way')
})
test('a replay file is checked before it is used', () => {
  assert.equal(readReplay(JSON.stringify(replay())).name, 'A')
  for (const bad of ['', 'null', '[]', '{"version":1}', JSON.stringify(replay({ x: [1] })), JSON.stringify(replay({ t: [] }))]) assert.throws(() => readReplay(bad), /not a StealthyPlot replay/)
})
test('the plan follows the way the robot went', () => {
  const p = sampleProject(), a = p.autos[0], first = simulate(p, a).decisions[0]
  for (const yes of [true, false]) {
    const c = choicesOf(p, a, replay({ marks: [{ t: 1, kind: 'choice', text: '', value: yes ? 1 : 0 }] }))
    assert.equal(c.get(first.stepId), yes)
    assert.equal(simulate(p, a, c).decisions[0].result, yes)
  }
})

const base = { when: 1, radius: 50.8, limit: 4.58 }
const found: Measured = {
  DELAY: { ...base, lag: 0.07 }, WHEELS: { ...base, wheels: 0.97 }, SPIN: { ...base, spinUp: 20, top: 4.2, reached: 4, volts: 11.5 },
  RUN: { ...base, accel: 6, brake: 5, ask: 9.17, gyro: true },
}
test('measured numbers make the plan match the robot', () => {
  const p = sampleProject(), a = adjust(p.robot, p.tuning, found), r = { ...p.robot, ...a.robot, effort: 1 }, l = limits(r)
  assert.ok(Math.abs(r.wheelRadius - p.robot.wheelRadius * 0.97) < 1e-4 && a.notes.some((n) => n.includes('kWheelRadius')))
  assert.ok(Math.abs(Math.min(l.accel, motorAccel(r, 0)) - 5) < 0.05, 'never plans to stop harder than it can')
  assert.ok(Math.abs(r.topSpeed - (4.2 * 0.97 * 12) / 11.5) < 0.01)
  assert.ok(Math.abs(r.moi - (r.mass * l.lever * 6) / 20) < 0.01)
  assert.equal(a.tuning.lead, 0.07)
  assert.ok(!inUse(a) && overshoot(found.RUN!, p.robot) > 0.5)
  const again = adjust({ ...p.robot, ...a.robot }, { ...p.tuning, ...a.tuning }, found)
  assert.ok(inUse(again), 'using them twice changes nothing')
})
test('skipped tests leave their numbers alone', () => {
  const p = sampleProject(), only = (m: Measured) => { const a = adjust(p.robot, p.tuning, m); return [...Object.keys(a.robot), ...Object.keys(a.tuning)].sort() }
  assert.deepEqual(only({}), [])
  assert.deepEqual(only({ DELAY: found.DELAY }), ['lead'])
  assert.deepEqual(only({ WHEELS: found.WHEELS }), ['wheelRadius'])
  assert.deepEqual(only({ SPIN: found.SPIN }), ['topSpeed'])
  assert.deepEqual(only({ RUN: found.RUN }), ['grip'])
  const good = adjust(p.robot, p.tuning, { RUN: { ...found.RUN!, accel: 14, brake: 9 } })
  assert.ok(good.robot.grip! <= p.robot.grip, 'a good start is no reason to brake later')
})
test('measured numbers that make no sense are left alone', () => {
  const p = sampleProject(), a = adjust(p.robot, p.tuning, { WHEELS: { ...base, wheels: 0.6 }, SPIN: { ...found.SPIN!, reached: 4.58, top: 4.58 } })
  assert.ok(!('wheelRadius' in a.robot) && !('topSpeed' in a.robot) && a.notes.length === 2)
  assert.deepEqual(readMeasured(''), {})
  assert.deepEqual(readMeasured('{"DELAY":{"lag":1},"WHEELS":null}'), {})
  assert.deepEqual(readMeasured(JSON.stringify(found)), found)
})
test('a replay shows overshooting', () => {
  const t = Array.from({ length: 41 }, (_, i) => i / 20), x = t.map((q) => (q < 1.2 ? 2 * q : 2.4 - (q - 1.2) * 0.5)), to = x.map((q, i) => (t[i] < 1 ? q : 2)), none = t.map(() => null)
  const s = replaySteps(replay({ t, x, y: t.map(() => 0), h: t.map(() => 0), v: t.map(() => 1), toX: to, toY: t.map(() => 0), toH: none, tagX: none, tagY: none, tagOk: none, time: 2, marks: [{ t: 0, kind: 'drive', text: 'Go', value: 1 }, { t: 2, kind: 'done', text: '', value: 0 }] }))
  assert.ok(Math.abs(s[0].past - 0.4) < 0.01, `${s[0].past}`)
  assert.equal(replaySteps(replay())[0].past, 0)
})
