// Writes robot/test/golden.json, which the Java test plans again and compares.
import test from 'node:test'
import assert from 'node:assert/strict'
import { writeFileSync, readFileSync, existsSync } from 'node:fs'
import { sampleProject } from '../src/core/field.ts'
import { allRoutes, forRobot, simulate } from '../src/core/flow.ts'
import { planDrive, type StartState } from '../src/core/path.ts'
import type { DriveStep, PathPoint } from '../src/core/types.ts'

const file = new URL('../../robot/test/golden.json', import.meta.url)
let seed = 7
const rnd = (a: number, b: number) => { seed = (seed * 48271) % 2147483647; return a + (seed / 2147483647) * (b - a) }

test('golden paths for the Java port', () => {
  const p = JSON.parse(JSON.stringify(sampleProject()))
  // Stable ids and the plain sample: the optimizer is timed, so its output can differ between runs.
  const cases: { start: StartState; drive: DriveStep; time: number; length: number; x: number[]; y: number[]; h: number[]; v: number[] }[] = []
  for (let c = 0; c < 40; c++) {
    const pts: PathPoint[] = Array.from({ length: 1 + (c % 4) }, (_, i) => ({ id: `p${i}`, x: rnd(1, 15), y: rnd(1, 7), h: rnd(0, 1) > 0.4 ? rnd(-3, 3) : null, in: null, out: rnd(0, 1) > 0.7 ? { x: rnd(-1, 1), y: rnd(-1, 1) } : null, speed: rnd(0, 1) > 0.8 ? rnd(0.5, 3) : null, slack: 0, spot: null }))
    const start = { x: rnd(1, 15), y: rnd(1, 7), h: rnd(-3, 3), speed: c % 3 ? 0 : rnd(0.2, 3), dir: rnd(-3, 3) }
    if (c === 5) { pts.length = 1; pts[0].x = start.x; pts[0].y = start.y; pts[0].h = 2 }
    const drive: DriveStep = {
      id: 'd', type: 'drive', name: `case ${c}`, points: pts, startOut: c % 4 === 2 ? { x: Math.cos(start.dir + (c % 8 === 2 ? 0.2 : 1)) * 0.7, y: Math.sin(start.dir + (c % 8 === 2 ? 0.2 : 1)) * 0.7 } : null, endSpeed: c % 5 === 0 ? 1.5 : 0, maxSpeed: c % 7 === 0 ? 2.5 : null, maxAccel: c % 6 === 0 ? 4 : null,
      aim: c % 8 === 3 ? { x: 4.6, y: 4, offset: 0.3 } : null, events: [], zones: c % 4 === 1 ? [{ id: 'z', from: 0.3, to: 0.6, maxSpeed: 1.2, maxAccel: 5, maxSpin: 2 }] : [], reroute: false, patience: 1,
    }
    const t = planDrive(start, drive, p.robot, p.field)
    const pick = (a: Float64Array) => Array.from({ length: 9 }, (_, i) => a[Math.round((i / 8) * (t.n - 1))])
    cases.push({ start, drive, time: t.time, length: t.length, x: pick(t.x), y: pick(t.y), h: pick(t.h), v: pick(t.v) })
  }
  const [yes, no] = allRoutes(p, p.autos[0])
  // Three drives in a row, for the Java test to run on its simulated robot.
  const leg = (name: string, x: number, y: number, h: number): DriveStep => ({ ...cases[0].drive, id: name, name, points: [{ id: name, x, y, h, in: null, out: null, speed: null, slack: 0, spot: null }], endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, zones: [] })
  p.autos.push({ id: 'joined', name: 'joined', start: { x: 6, y: 1.5, h: 0 }, steps: [leg('A', 7.8, 2.5, 0), leg('B', 8.6, 4.6, 1.5), leg('D', 10.5, 6, 0)] })
  const joined = simulate(p, p.autos[1])
  const text = JSON.stringify({ project: forRobot(p), cases, sampleTime: yes.run.time, otherTime: no.run.time, joinedTime: joined.time })
  if (process.env.UPDATE_GOLDEN || !existsSync(file)) writeFileSync(file, text)
  const old = JSON.parse(readFileSync(file, 'utf8'))
  cases.forEach((c, i) => assert.ok(Math.abs(c.time - old.cases[i].time) < 1e-9, `case ${i} changed. If that is on purpose, run with UPDATE_GOLDEN=1 and update PathPlan.java`))
})
