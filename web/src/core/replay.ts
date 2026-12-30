// What the robot wrote down about an auto it ran. Written by robot/library/core/Recorder.java.
import { simulate } from './flow.ts'
import type { Auto, Pose, Project, XY } from './types.ts'

export interface Mark { t: number; kind: 'drive' | 'action' | 'wait' | 'done' | 'start' | 'choice' | 'slip' | 'around'; text: string; value: number }
export interface Replay {
  version: 1; auto: string; name: string; when: number; match: string; red: boolean; limit: number; time: number
  /** the lowest battery voltage */
  volts: number | null
  marks: Mark[]
  t: number[]; x: number[]; y: number[]; h: number[]; v: number[]
  /** where on its line it should have been. null when it wasn't driving */
  toX: (number | null)[]; toY: (number | null)[]; toH: (number | null)[]
  /** tag readings, when there was a new one. tagOk is 0 for one it didn't believe */
  tagX: (number | null)[]; tagY: (number | null)[]; tagOk: (number | null)[]
}

const NUMBERS = ['t', 'x', 'y', 'h', 'v'] as const, MAYBE = ['toX', 'toY', 'toH', 'tagX', 'tagY', 'tagOk'] as const
export function readReplay(text: string): Replay {
  let d: any
  try { d = JSON.parse(text) } catch { throw new Error('This is not a StealthyPlot replay.') }
  const n = d?.t?.length, ok = d?.version === 1 && n > 0 && Array.isArray(d.marks) && Number.isFinite(d.time)
    && NUMBERS.every((k) => Array.isArray(d[k]) && d[k].length === n && d[k].every(Number.isFinite)) && MAYBE.every((k) => Array.isArray(d[k]) && d[k].length === n)
  if (!ok) throw new Error('This is not a StealthyPlot replay.')
  return d
}

/** The last row at or before t. */
export function rowAt(r: Replay, t: number): number {
  let a = 0, b = r.t.length - 1
  while (a < b) { const m = Math.ceil((a + b) / 2); if (r.t[m] <= t) a = m; else b = m - 1 }
  return a
}
export function replayPose(r: Replay, t: number): Pose {
  const i = rowAt(r, t), j = Math.min(r.t.length - 1, i + 1), u = j === i ? 0 : Math.max(0, Math.min(1, (t - r.t[i]) / (r.t[j] - r.t[i])))
  const turn = Math.atan2(Math.sin(r.h[j] - r.h[i]), Math.cos(r.h[j] - r.h[i]))
  // A corrected position is a jump. Sliding across it would show a drive that never happened.
  if (Math.hypot(r.x[j] - r.x[i], r.y[j] - r.y[i]) > 0.5) return { x: r.x[i], y: r.y[i], h: r.h[i] }
  return { x: r.x[i] + (r.x[j] - r.x[i]) * u, y: r.y[i] + (r.y[j] - r.y[i]) * u, h: r.h[i] + turn * u }
}
export const aimedAt = (r: Replay, t: number): XY | null => { const i = rowAt(r, t), x = r.toX[i], y = r.toY[i]; return x === null || y === null ? null : { x, y } }

export interface ReplayStep { kind: 'drive' | 'action' | 'wait'; name: string; t0: number; t1: number; planned: number; /** farthest from its line in meters, and when */ off: number; offAt: number; /** how far it slid past where it should have stopped, in meters */ past: number; note: string }
export function replaySteps(r: Replay): ReplayStep[] {
  const out = new Map<number, ReplayStep>()
  r.marks.forEach((m, i) => {
    if (m.kind === 'drive' || m.kind === 'action' || m.kind === 'wait') out.set(i, { kind: m.kind, name: m.text, t0: m.t, t1: NaN, planned: m.value, off: 0, offAt: m.t, past: 0, note: '' })
    else if (m.kind === 'done') { const s = out.get(m.value); if (s) { s.t1 = m.t; s.note = m.text } }
  })
  const list = [...out.values()]
  // A step that was cut off has no end of its own.
  for (const s of list) if (Number.isNaN(s.t1)) { s.t1 = r.time; s.note = 'cut off' }
  for (const s of list) if (s.kind === 'drive') for (let i = rowAt(r, s.t0); i < r.t.length && r.t[i] <= s.t1; i++) {
    const x = r.toX[i], y = r.toY[i]
    if (x === null || y === null || r.t[i] < s.t0 - 1e-6) continue
    const d = Math.hypot(r.x[i] - x, r.y[i] - y)
    if (d > s.off) { s.off = d; s.offAt = r.t[i] }
  }
  for (const s of list) if (s.kind === 'drive') s.past = slidPast(r, s)
  return list
}
function slidPast(r: Replay, s: ReplayStep): number {
  const rows: number[] = []
  for (let i = rowAt(r, s.t0); i < r.t.length && r.t[i] <= s.t1 + 1e-6; i++) if (r.toX[i] !== null && r.t[i] >= s.t0 - 1e-6) rows.push(i)
  if (rows.length < 3) return 0
  const end = rows[rows.length - 1], ex = r.toX[end]!, ey = r.toY[end]!, at = (i: number) => Math.hypot(r.toX[i]! - ex, r.toY[i]! - ey)
  // The way it was heading when it got there.
  const before = rows.filter((i) => at(i) > 0.15).pop()
  if (before === undefined) return 0
  const d = at(before), ux = (ex - r.toX[before]!) / d, uy = (ey - r.toY[before]!) / d
  return Math.max(0, ...rows.filter((i) => at(i) < 0.01).map((i) => (r.x[i] - ex) * ux + (r.y[i] - ey) * uy))
}

/** Which way each decision went, so the plan can be shown on the same route. */
export function choicesOf(p: Project, auto: Auto, r: Replay): Map<string, boolean> {
  const choices = new Map<string, boolean>()
  r.marks.filter((m) => m.kind === 'choice').forEach((m, i) => {
    const d = simulate(p, auto, choices).decisions[i]
    if (d && !choices.has(d.stepId)) choices.set(d.stepId, m.value === 1)
  })
  return choices
}
/** Share of tag readings it didn't believe, 0 to 1, or null if there were none. */
export function ignoredTags(r: Replay): number | null {
  const all = r.tagOk.filter((x) => x !== null)
  return all.length ? all.filter((x) => x === 0).length / all.length : null
}
