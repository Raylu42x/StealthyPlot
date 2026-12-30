// Back-to-back drives run into each other without stopping. This works out how: which way to be
// heading where they meet, and the fastest speed the next drive can take over at. The result is two
// ordinary drives, so the simulation and the robot need no special case.
import { hitDepth } from './collide.ts'
import { planDrive, wrap, type StartState, type Trajectory } from './path.ts'
import type { DriveStep, Field, Pose, Robot, Step, XY } from './types.ts'

export type Planner = (from: StartState, d: DriveStep) => Trajectory
export interface Cost { time: number; hit: number; cost: number }
/** How one drive meets the next. speed 0: stopping in between is quicker, or the only way past a wall. */
export interface Link { /** as it was joined */ drive: DriveStep; next: DriveStep; speed: number }

export const PAD = 0.04
/** Overlap that counts as hitting a wall (m). */
export const TOUCH = 0.01
/** Slower than this isn't worth calling moving, and the robot couldn't tell which way it is going. */
const SLOWEST = 0.3

function cost(tr: Trajectory, robot: Robot, field: Field): Cost {
  let hit = 0, sum = 0
  for (let i = 0; i < tr.n; i += 2) {
    const depth = hitDepth({ x: tr.x[i], y: tr.y[i], h: tr.h[i] }, robot, field, PAD)
    if (depth > 0) { hit = Math.max(hit, depth); sum += depth }
  }
  return { time: tr.time, hit, cost: tr.time + (hit > 0 ? 3 + 20 * hit + 2 * sum : 0) }
}
export const driveCost = (start: StartState, d: DriveStep, robot: Robot, field: Field): Cost => cost(planDrive(start, d, robot, field), robot, field)

const endOf = (tr: Trajectory): StartState => { const i = tr.n - 1; return { x: tr.x[i], y: tr.y[i], h: wrap(tr.h[i]), speed: tr.spin ? 0 : tr.v[i], dir: tr.dir[i] } }
const endHeading = (h: number, d: DriveStep) => {
  const e = d.points[d.points.length - 1]
  return d.aim ? Math.atan2(d.aim.y - e.y, d.aim.x - e.x) + d.aim.offset : d.points.reduce((a, q) => q.h ?? a, h)
}
/** The fastest this drive can be entered while already going its way. */
const entry = (at: Pose, dir: number, d: DriveStep, plan: Planner) => { const tr = plan({ x: at.x, y: at.y, h: at.h, speed: 99, dir }, d); return tr.spin ? 0 : tr.v[0] }

/** Drives run one into the next, ending with `after` if given. Fills in the speed at each meeting point. */
export function chain(start: StartState, list: DriveStep[], after: DriveStep | null, plan: Planner, robot: Robot, field: Field): { drives: DriveStep[]; total: Cost } {
  const drives = [...list], heads: number[] = []
  let h = start.h
  for (const d of drives) heads.push(h = endHeading(h, d))
  for (let i = drives.length - 1; i >= 0; i--) {
    const next = drives[i + 1] ?? after, d = drives[i], e = d.points[d.points.length - 1]
    if (next && e.in) drives[i] = { ...d, endSpeed: entry({ x: e.x, y: e.y, h: heads[i] }, Math.atan2(-e.in.y, -e.in.x), next, plan) }
  }
  let at = start
  const total: Cost = { time: 0, hit: 0, cost: 0 }
  for (const d of after ? [...drives, after] : drives) {
    const tr = plan(at, d), c = cost(tr, robot, field)
    total.time += c.time; total.cost += c.cost; total.hit = Math.max(total.hit, c.hit)
    at = endOf(tr)
  }
  return { drives, total }
}

const angle = (q: XY) => Math.atan2(q.y, q.x), size = (q: XY) => Math.hypot(q.x, q.y)
/** `a` changed so that it runs into `b`, or null when stopping in between is better. */
function join(start: StartState, a: DriveStep, b: DriveStep, plan: Planner, robot: Robot, field: Field): DriveStep | null {
  const e = a.points[a.points.length - 1], before = a.points[a.points.length - 2] ?? start, first = b.points[0]
  const la = Math.hypot(e.x - before.x, e.y - before.y), lb = Math.hypot(first.x - e.x, first.y - e.y)
  if (la < 0.05 || lb < 0.05) return null
  const stopped = plan(start, a)
  if (stopped.spin) return null
  const mine = e.in && size(e.in) > 1e-6 ? angle({ x: -e.in.x, y: -e.in.y }) : null
  const theirs = b.startOut && size(b.startOut) > 1e-6 ? angle(b.startOut) : null
  // The same smooth direction a waypoint in the middle of one drive would get.
  const ua = lb / la, ub = la / lb
  const smooth = angle({ x: (e.x - before.x) * ua + (first.x - e.x) * ub, y: (e.y - before.y) * ua + (first.y - e.y) * ub })
  // A curve shaped by hand is kept. Two that disagree were made for stopping here, so try all three.
  const tries = mine === null ? [theirs ?? smooth] : theirs === null || Math.abs(wrap(mine - theirs)) < 0.02 ? [mine] : [mine, theirs, smooth]
  const rest: StartState = { ...endOf(stopped), speed: 0 }
  let best = cost(stopped, robot, field).cost + cost(plan(rest, b), robot, field).cost - 0.02, won: DriveStep | null = null
  for (const dir of tries) {
    const l = dir === mine ? size(e.in!) : la * 0.38
    const d = { ...a, points: [...a.points.slice(0, -1), { ...e, in: { x: -Math.cos(dir) * l, y: -Math.sin(dir) * l } }] }
    const r = chain(start, [d], b, plan, robot, field), out = r.drives[0]
    if (r.total.cost < best && endOf(plan(start, out)).speed > SLOWEST) { best = r.total.cost; won = out }
  }
  return won
}

const canJoin = (a: Step, b: Step | null): b is DriveStep => a.type === 'drive' && !a.halt && a.endSpeed <= 0 && a.points.length > 0 && b?.type === 'drive' && b.points.length > 0
type FirstOf = (s: Step) => Step | null
/** What surely runs right after each step. A decision or loop could go either way, so nothing does. */
function visit(list: Step[], after: Step | null, first: FirstOf, on: (s: Step, next: Step | null) => Step): Step[] {
  const out = [...list]
  let next = after
  for (let i = list.length - 1; i >= 0; i--) {
    let s = list[i]
    if (s.type === 'if') s = { ...s, yes: visit(s.yes, next, first, on), no: visit(s.no, next, first, on), ...(s.timed && { timed: visit(s.timed, null, first, on) }) }
    else if (s.type === 'repeat') s = { ...s, steps: visit(s.steps, null, first, on) }
    else if (s.type === 'together') s = { ...s, lanes: s.lanes.map((l) => visit(l, null, first, on)) }
    out[i] = s = on(s, next)
    next = first(s)
  }
  return out
}
export function hasPairs(steps: Step[], first: FirstOf): boolean {
  let any = false
  visit(steps, null, first, (s, n) => { any ||= canJoin(s, n); return s })
  return any
}
/** Drives in `after` that hit a wall, as the planner warns about it, and didn't in `before`. */
export function newHits(before: Map<string, Trajectory>, after: Map<string, Trajectory>, robot: Robot, field: Field): string[] {
  const hits = (tr: Trajectory) => { for (let i = 0; i < tr.n; i += 2) if (hitDepth({ x: tr.x[i], y: tr.y[i], h: tr.h[i] }, robot, field) > TOUCH) return true; return false }
  return [...after].filter(([id, tr]) => { const old = before.get(id); return old && old !== tr && hits(tr) && !hits(old) }).map(([id]) => id)
}
/** Makes every drive that is followed by another run into it, last pair first. */
export function blend(steps: Step[], starts: Map<string, StartState>, first: FirstOf, plan: Planner, robot: Robot, field: Field, apart: Set<string>): { steps: Step[]; links: Map<string, Link> } {
  const links = new Map<string, Link>(), known = new Map<string, DriveStep | null>()
  const out = visit(steps, null, first, (s, next) => {
    const at = starts.get(s.id)
    if (!at || !canJoin(s, next)) return s
    const d = s as DriveStep, key = `${d.id}>${next.id}>${next.endSpeed}`
    if (!known.has(key)) known.set(key, apart.has(d.id) ? null : join({ ...at, speed: 0 }, d, next, plan, robot, field))
    const won = known.get(key)!
    if (!links.has(d.id) || won) links.set(d.id, { drive: won ?? d, next, speed: won?.endSpeed ?? 0 })
    return won ?? s
  })
  return { steps: out, links }
}
