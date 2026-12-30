import test from 'node:test'
import assert from 'node:assert/strict'
import { findConflicts, flipPose, ghostOf, overlap, trackOf, worstConflicts } from '../src/core/conflicts.ts'
import { allRoutes, simulate } from '../src/core/flow.ts'
import { sampleProject, emptyAuto } from '../src/core/field.ts'
import type { Auto, DriveStep, OtherRobot, Project } from '../src/core/types.ts'

const big = { length: 0.9, width: 0.9 }, small = { length: 0.6, width: 0.6 }
const drive = (x: number, y: number): DriveStep => ({ id: `d${x}${y}`, type: 'drive', name: 'd', points: [{ id: `p${x}${y}`, x, y, h: null, in: null, out: null, speed: null, slack: 0, spot: null }], startOut: null, endSpeed: 0, maxSpeed: 2, maxAccel: null, aim: null, events: [], zones: [], reroute: false, patience: 1 })
const line = (id: string, x: number, y: number, x2: number, y2: number): Auto => ({ ...emptyAuto(id), id, start: { x, y, h: 0 }, steps: [drive(x2, y2)] })
const other = (auto: string, extra: Partial<OtherRobot> = {}): OtherRobot => ({ id: 'o', name: '', color: '#fff', auto, from: null, length: 0.8, width: 0.8, topSpeed: 4.58, delay: 0, red: false, show: true, check: true, ...extra })
function crossing(): Project {
  const p = sampleProject()
  p.field.shapes = []
  p.autos = [line('a', 5, 4, 11, 4), line('b', 8, 1, 8, 7)] // meet in the middle, halfway through both
  return p
}
const check = (p: Project, o: OtherRobot, buffer = p.buffer) => findConflicts(trackOf(simulate(p, p.autos[0]), p.autos[0].start, p.robot, p.autoSeconds), ghostOf(p, o)!.track, buffer)

test('boxes overlap by their real size and angle', () => {
  assert.equal(overlap({ x: 0, y: 0, h: 0 }, big, { x: 0.89, y: 0, h: 0 }, big), true)
  assert.equal(overlap({ x: 0, y: 0, h: 0 }, big, { x: 0.91, y: 0, h: 0 }, big), false)
  assert.equal(overlap({ x: 0, y: 0, h: 0 }, big, { x: 1.05, y: 0, h: Math.PI / 4 }, big), true) // a corner sticks out
  assert.equal(overlap({ x: 0, y: 0, h: 0 }, small, { x: 0.8, y: 0, h: 0 }, small), false)
  assert.equal(overlap({ x: 5, y: 2, h: 1 }, big, { x: 5.7, y: 2.2, h: -0.4 }, small), overlap({ x: 5.7, y: 2.2, h: -0.4 }, small, { x: 5, y: 2, h: 1 }, big))
})
test('crossing paths collide, and a delay longer than the buffer clears them', () => {
  const p = crossing()
  const hit = check(p, other('b'))
  assert.equal(hit.length, 1)
  assert.equal(hit[0].gap, 0)
  assert.ok(Math.abs(hit[0].a.x - 8) < 1)
  // 2 m/s and about 1.7 m to clear each other, so 1.5 s late misses by under a second
  const late = check(p, other('b', { delay: 1.5 }))
  assert.equal(late.length, 1)
  assert.ok(late[0].gap > 0.4 && late[0].gap < 1, `gap ${late[0].gap}`)
  assert.equal(check(p, other('b', { delay: 1.5 }), 0).length, 0)
  assert.equal(check(p, other('b', { delay: 4 })).length, 0)
})
test('a parked robot is still in the way', () => {
  const p = crossing()
  p.autos[1] = { ...emptyAuto('b'), id: 'b', start: { x: 9, y: 4, h: 0 } }
  assert.equal(check(p, other('b'))[0].gap, 0)
  p.autos[1].start.y = 2
  assert.equal(check(p, other('b')).length, 0)
})
test('red robots are flipped, and the worst case covers every route', () => {
  const p = sampleProject(), f = p.field, q = flipPose({ x: 1, y: 2, h: 0.5 }, f), back = flipPose(q, f)
  assert.ok(Math.hypot(back.x - 1, back.y - 2) < 1e-9 && Math.abs(back.h - 0.5) < 1e-9)
  const twin = ghostOf(p, other(p.autos[0].id))!, w = worstConflicts(p, p.autos[0], allRoutes(p, p.autos[0]), [twin])
  assert.equal(w[0].gap, 0)
  const t0 = performance.now(); for (let i = 0; i < 10; i++) worstConflicts(p, p.autos[0], allRoutes(p, p.autos[0]), [twin, twin])
  console.log(`checking 2 robots over every route: ${((performance.now() - t0) / 10).toFixed(1)} ms`)
})
