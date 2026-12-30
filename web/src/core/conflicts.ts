// Finds where two robots would be in the same place at nearly the same time.
import { depthInto } from './collide.ts'
import { allRoutes, poseAt, simulate, type Route, type Run } from './flow.ts'
import { wrap } from './path.ts'
import type { Auto, Field, FieldShape, OtherRobot, Pose, Project } from './types.ts'

const DT = 0.05
export interface Size { length: number; width: number }
/** Where a robot is every DT seconds, from the start of auto until the clock runs out. */
export interface Track { size: Size; poses: Pose[] }
export interface Conflict {
  /** when the first robot is there: from, to, and the closest call */
  t0: number; t1: number; t: number
  /** when the second robot is there, and how many seconds apart that is */
  other: number; gap: number
  a: Pose; b: Pose
}

export const flipPose = (p: Pose, f: Field): Pose => f.symmetry === 'rotate' ? { x: f.length - p.x, y: f.width - p.y, h: wrap(p.h + Math.PI) } : { x: f.length - p.x, y: p.y, h: wrap(Math.PI - p.h) }

export function poseOf(run: Run, start: Pose, t: number, o?: { delay: number; red: boolean }, field?: Field): Pose {
  const p = poseAt(run.spans, { ...start, speed: 0, dir: 0 }, Math.max(0, t - (o?.delay ?? 0)))
  return o?.red && field ? flipPose(p, field) : { x: p.x, y: p.y, h: p.h }
}
/** Parked robots still take up space, so tracks run to the end of auto. */
export function trackOf(run: Run, start: Pose, size: Size, seconds: number, o?: { delay: number; red: boolean }, field?: Field): Track {
  const n = Math.ceil(Math.max(seconds, run.time + (o?.delay ?? 0)) / DT) + 1
  return { size, poses: Array.from({ length: n }, (_, i) => poseOf(run, start, i * DT, o, field)) }
}

export function overlap(a: Pose, sa: Size, b: Pose, sb: Size): boolean {
  const dx = a.x - b.x, dy = a.y - b.y, r = (Math.hypot(sa.length, sa.width) + Math.hypot(sb.length, sb.width)) / 2
  if (dx * dx + dy * dy > r * r) return false
  // Measured from b, b is an ordinary upright box.
  const c = Math.cos(b.h), s = Math.sin(b.h)
  return depthInto({ x: dx * c + dy * s, y: -dx * s + dy * c, h: a.h - b.h }, sa, { x: 0, y: 0, w: sb.length, h: sb.width } as FieldShape) > 0
}

/** Every stretch where a and b overlap when either one is up to `buffer` seconds early or late. */
export function findConflicts(a: Track, b: Track, buffer: number): Conflict[] {
  const out: Conflict[] = [], n = Math.max(a.poses.length, b.poses.length), m = Math.round(buffer / DT)
  const at = (t: Track, i: number) => t.poses[Math.min(i, t.poses.length - 1)]
  let cur: Conflict | null = null
  for (let i = 0; i < n; i++) {
    const p = at(a, i)
    let hit = -1
    for (let d = 0; d <= m && hit < 0; d++) {
      if (i + d < n && overlap(p, a.size, at(b, i + d), b.size)) hit = i + d
      else if (d && i - d >= 0 && overlap(p, a.size, at(b, i - d), b.size)) hit = i - d
    }
    if (hit < 0) { cur = null; continue }
    const gap = Math.abs(hit - i) * DT
    if (!cur) out.push(cur = { t0: i * DT, t1: i * DT, t: i * DT, other: hit * DT, gap, a: p, b: at(b, hit) })
    cur.t1 = i * DT
    if (gap < cur.gap) { cur.t = i * DT; cur.other = hit * DT; cur.gap = gap; cur.a = p; cur.b = at(b, hit) }
  }
  return out
}

/** Another robot, worked out and ready to draw. */
export interface Ghost { o: OtherRobot; name: string; auto: Auto; project: Project; run: Run; end: number; track: Track }
export function ghostOf(p: Project, o: OtherRobot): Ghost | null {
  const from = o.from ?? p, auto = from.autos.find((a) => a.id === o.auto)
  if (!auto) return null
  const project: Project = { ...from, field: p.field, autoSeconds: p.autoSeconds, robot: { ...from.robot, length: o.length, width: o.width, topSpeed: o.topSpeed } }
  const run = simulate(project, auto)
  return { o, name: o.name || auto.name, auto, project, run, end: run.time + o.delay, track: trackOf(run, auto.start, o, p.autoSeconds, o, p.field) }
}

export interface RouteConflict extends Conflict { name: string; choices: Route['choices'] }
/** The closest call with each other robot over every way both autos could go. */
export function worstConflicts(p: Project, auto: Auto, routes: Route[], ghosts: Ghost[]): RouteConflict[] {
  const mine = routes.slice(0, 16).map((r) => ({ r, k: trackOf(r.run, auto.start, p.robot, p.autoSeconds) }))
  return ghosts.filter((g) => g.o.check).flatMap((g) => {
    let best: RouteConflict | null = null
    const theirs = [g.track, ...allRoutes(g.project, g.auto).slice(0, 16).map((r) => trackOf(r.run, g.auto.start, g.o, p.autoSeconds, g.o, p.field))]
    for (const { r, k } of mine) for (const b of theirs) for (const c of findConflicts(k, b, p.buffer)) if (!best || c.gap < best.gap) best = { ...c, name: g.name, choices: r.choices }
    return best ? [best] : []
  })
}
export const describeGap = (gap: number) => (gap < 0.075 ? 'at the same moment' : `${gap.toFixed(1)} s apart`)
