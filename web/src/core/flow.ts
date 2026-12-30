// Walks an auto the way the robot would and lays it out on a clock.
import type { RejoinStep, Action, Auto, Check, DriveStep, Pose, Project, Step } from './types.ts'
import { blend, hasPairs, newHits, type Link } from './blend.ts'
import { expand, hasRejoin, joinDrive } from './join.ts'
import { planDrive, sampleAt, timeAtFraction, wrap, type StartState, type Trajectory } from './path.ts'

export interface Span {
  key: string; stepId: string; kind: 'drive' | 'action' | 'wait'
  label: string; color: string; t0: number; t1: number
  /** 0 = main line, 1 = alongside */
  track: 0 | 1
  tr?: Trajectory; from: StartState
  /** the drive as it was run, for a drive */
  drive?: DriveStep
  actionId?: string
  /** the call step this came through, if any */
  owner?: string
}
export interface Decision { stepId: string; t: number; result: boolean; asked: boolean; owner?: string }
export interface Run { spans: Span[]; decisions: Decision[]; time: number; end: StartState; starts: Map<string, StartState>; /** drives that were merged into partway */ joined: Set<string>; stopped: boolean }

export const DRIVE_COLOR = '#5b9dff'
const cache = new Map<string, Trajectory>()

export function cachedDrive(p: Project, from: StartState, d: DriveStep): Trajectory {
  const { name: _n, events: _e, patience: _p, id: _i, reroute: _r, joins: _j, halt: _h, ...shape } = d
  const slow = p.field.shapes.filter((s) => s.kind === 'slow')
  const key = JSON.stringify([from, shape, { ...p.robot, cameras: 0 }, slow])
  let t = cache.get(key)
  if (!t) {
    if (cache.size > 3000) cache.clear()
    t = planDrive(from, d, p.robot, p.field)
    cache.set(key, t)
  }
  return t
}

/** Tags a camera could see from this pose (distance, field of view, facing the camera). */
export function visibleTags(p: Project, pose: Pose): number[] {
  const out: number[] = []
  for (const tag of p.field.tags) for (const c of p.robot.cameras) {
    const cx = pose.x + Math.cos(pose.h) * c.x - Math.sin(pose.h) * c.y, cy = pose.y + Math.sin(pose.h) * c.x + Math.cos(pose.h) * c.y
    const dx = tag.x - cx, dy = tag.y - cy, d = Math.hypot(dx, dy)
    if (d > c.range || d < 0.2) continue
    const bearing = Math.atan2(dy, dx)
    if (Math.abs(wrap(bearing - pose.h - c.yaw)) > c.fov / 2) continue
    if (Math.abs(wrap(bearing + Math.PI - tag.yaw)) > (70 * Math.PI) / 180) continue
    out.push(tag.id); break
  }
  return out
}

/** True if only the real robot can know the answer, so the planner has to be told. */
export const needsGuess = (c: Check | null) => c?.kind === 'condition'

interface State { at: StartState; t: number; stopped: boolean }

interface Solved { p: Project; steps: Step[]; links: Map<string, Link> }
const solved = new WeakMap<Auto, Solved>(), busy = new Set<string>()
/** The steps with every rejoin turned into an ordinary drive, and back-to-back drives joined. This is what runs, here and on the robot. */
export const plainSteps = (p: Project, auto: Auto): Step[] => solve(p, auto).steps
/** Drives in this auto that have another drive right after them, and how fast the robot goes from one to the other. */
export const linksOf = (p: Project, auto: Auto): Map<string, Link> => solve(p, auto).links

function solve(p: Project, auto: Auto): Solved {
  const as = { p, steps: auto.steps, links: new Map() }
  if (busy.has(auto.id)) return as
  const old = solved.get(auto)
  if (old?.p === p) return old
  busy.add(auto.id)
  try {
    const startsOf = (a: Auto) => { const m = new Map<string, StartState>(); for (const r of allRoutes(p, a)) for (const [k, v] of r.run.starts) if (!m.has(k)) m.set(k, v); for (const [k, v] of cover(p, a).starts) if (!m.has(k)) m.set(k, v); return m }
    const first = (s: Step): Step | null => { const b = s.type === 'call' && p.autos.find((a) => a.id === s.block); return b ? plainSteps(p, b)[0] ?? null : s }
    const flow = (steps: Step[]) => {
      if (!hasPairs(steps, first)) return { steps, links: new Map<string, Link>() }
      const paths = (r: Run) => { const m = new Map<string, Trajectory>(); for (const s of r.spans) if (s.tr && !m.has(s.stepId)) m.set(s.stepId, s.tr); return m }
      const stopping = cover(p, { ...auto, steps }), apart = new Set<string>()
      for (;;) {
        const r = blend(steps, stopping.starts, first, (s, d) => cachedDrive(p, s, d), p.robot, p.field, apart), size = apart.size
        // Each pair was judged by itself. If the whole run now brushes a wall, stop around that drive after all.
        const bad = newHits(paths(stopping), paths(cover(p, { ...auto, steps: r.steps })), p.robot, p.field)
        for (const [id, link] of r.links) if (link.speed > 0 && (bad.includes(id) || bad.includes(link.next.id))) apart.add(id)
        if (apart.size === size) return r
      }
    }
    const done = (r: { steps: Step[]; links: Map<string, Link> }) => { const s = { p, ...r }; solved.set(auto, s); return s }
    if (!hasRejoin(auto.steps)) return done(flow(auto.steps))
    // First where each target path begins, then where each rejoin begins.
    const joinedUp = flow(auto.steps).steps, shaped = new Map(allSteps(joinedUp).map((s) => [s.id, s]))
    const targets = startsOf({ ...auto, steps: joinedUp })
    const make = (begins: Map<string, StartState> | null) => (r: RejoinStep, d: DriveStep) => {
      const at = targets.get(d.id), as = { ...(shaped.get(d.id) as DriveStep), endSpeed: d.endSpeed }
      return at && d.points.length ? joinDrive(p, r, as, cachedDrive(p, at, as), at, begins?.get(r.id) ?? null) : null
    }
    const begins = startsOf({ ...auto, steps: expand(auto.steps, make(null)) })
    return done(flow(expand(auto.steps, make(begins))))
  } finally { busy.delete(auto.id) }
}

/** What the robot gets: `run` holds the steps with rejoins and joined drives worked out, next to the ones the planner edits. */
export const forRobot = (p: Project) => ({ ...p, others: undefined, autos: p.autos.map((a) => { const run = plainSteps(p, a); return run === a.steps ? a : { ...a, run } }), field: { ...p.field, image: null } })

export function simulate(p: Project, auto: Auto, overrides: Map<string, boolean> = new Map(), both = false): Run {
  const spans: Span[] = [], decisions: Decision[] = [], starts = new Map<string, StartState>(), joined = new Set<string>()
  const action = (id: string): Action | undefined => p.actions.find((a) => a.id === id)

  const ask = (c: Check, guess: boolean, st: State, lane: Step[] | null): boolean => {
    let r: boolean
    switch (c.kind) {
      case 'condition': return guess // the guess is already the final answer
      case 'timeLeft': r = p.autoSeconds - st.t > c.seconds; break
      case 'canFinish': r = st.t + laneTime(lane ?? [], st) + c.spare <= p.autoSeconds; break
      case 'tag': { const v = visibleTags(p, st.at); r = c.tag === 0 ? v.length > 0 : v.includes(c.tag); break }
      case 'zone': r = Math.abs(st.at.x - c.rect.x) <= c.rect.w / 2 && Math.abs(st.at.y - c.rect.y) <= c.rect.h / 2; break
    }
    return c.not ? !r : r
  }
  const laneTime = (steps: Step[], st: State) => {
    const s2: State = { at: { ...st.at }, t: st.t, stopped: false }
    walk(steps, s2, '~', false, 0)
    return s2.t - st.t
  }

  const walk = (steps: Step[], st: State, prefix: string, rec: boolean, track: 0 | 1) => {
    for (const step of steps) {
      if (st.stopped || st.t > 120) return
      const key = prefix + step.id
      if (rec && !starts.has(step.id)) starts.set(step.id, { ...st.at })
      const add = (kind: Span['kind'], label: string, color: string, dt: number, extra: Partial<Span> = {}) => {
        if (rec) spans.push({ key, stepId: step.id, kind, label, color, t0: st.t, t1: st.t + dt, track, from: { ...st.at }, ...extra })
      }
      switch (step.type) {
        case 'drive': {
          const tr = cachedDrive(p, st.at, step)
          add('drive', step.name || 'Drive', DRIVE_COLOR, tr.time, { tr, drive: step })
          if (rec && step.joins) joined.add(step.joins)
          if (rec) for (const e of step.events) {
            const a = action(e.action); if (!a) continue
            const t0 = st.t + timeAtFraction(tr, e.at)
            spans.push({ key: key + e.id, stepId: step.id, kind: 'action', label: a.name, color: a.color, t0, t1: e.to !== null ? Math.max(t0, st.t + timeAtFraction(tr, e.to)) : t0 + a.seconds, track: 1, from: st.at, actionId: a.id })
          }
          const e = sampleAt(tr, tr.time)
          st.at = { x: e.x, y: e.y, h: wrap(e.h), speed: tr.spin ? 0 : e.v, dir: e.dir }
          st.t += tr.time
          break
        }
        case 'action': {
          const a = action(step.action)
          const dt = a ? Math.min(a.seconds, step.timeout ?? Infinity) : 0
          add('action', a?.name ?? 'Missing action', a?.color ?? '#e5484d', dt, { actionId: a?.id, track: step.wait ? track : 1 })
          if (step.wait) { st.t += dt; st.at.speed = 0 }
          break
        }
        case 'wait': add('wait', 'Wait', '#6b7682', step.seconds); st.t += step.seconds; st.at.speed = 0; break
        case 'until': { const dt = Math.min(step.simSeconds, step.timeout); add('wait', 'Wait until', '#6b7682', dt); st.t += dt; st.at.speed = 0; break }
        case 'if': {
          const guess = overrides.get(step.id) ?? step.sim
          const r = ask(step.check, guess, st, step.timed ?? step.yes)
          if (rec) decisions.push({ stepId: step.id, t: st.t, result: r, asked: needsGuess(step.check) })
          if (both && rec) {
            // Look down the side this preview wouldn't take, and carry on from there if the other one stops.
            const other: State = { at: { ...st.at }, t: st.t, stopped: false }
            walk(r ? step.no : step.yes, other, prefix, rec, track)
            walk(r ? step.yes : step.no, st, prefix, rec, track)
            if (st.stopped && !other.stopped) Object.assign(st, other)
            break
          }
          walk(r ? step.yes : step.no, st, prefix, rec, track)
          break
        }
        case 'repeat':
          for (let i = 0; i < Math.min(step.times, 30) && !st.stopped; i++) {
            if (step.check) {
              const r = ask(step.check, overrides.get(step.id) ?? step.sim, st, step.steps)
              if (rec) decisions.push({ stepId: step.id, t: st.t, result: r, asked: needsGuess(step.check) })
              if (!r) { if (both && rec && i === 0) walk(step.steps, { at: { ...st.at }, t: st.t, stopped: false }, `${prefix}0.`, rec, track); break }
            }
            walk(step.steps, st, `${prefix}${i}.`, rec, track)
          }
          break
        case 'together': {
          const ends = step.lanes.map((lane, i) => {
            const s2: State = { at: { ...st.at }, t: st.t, stopped: false }
            walk(lane, s2, prefix, rec, i === 0 ? track : 1)
            return s2
          })
          if (!ends.length) break
          const t = step.until === 'all' ? Math.max(...ends.map((e) => e.t)) : Math.min(...ends.map((e) => e.t))
          if (rec) for (const s of spans) if (s.t1 > t && step.lanes.some((l) => contains(l, s.stepId)) && s.t0 >= st.t) s.t1 = Math.max(s.t0, t)
          const mover = ends.find((_, i) => hasDrive(step.lanes[i])) ?? ends[0]
          let at = mover.at
          if (rec && mover.t > t) at = poseAt(spans, st.at, t) as StartState
          st.at = { ...at, speed: mover.t < t ? 0 : at.speed }; st.t = t
          st.stopped = ends.some((e) => e.stopped)
          break
        }
        case 'call': {
          const b = p.autos.find((a) => a.id === step.block)
          if (!b || prefix.split('/').length > 8) break // missing, or a block that ends up calling itself
          const n = spans.length, nd = decisions.length
          walk(plainSteps(p, b), st, `${prefix}${step.id}/`, rec, track)
          // To this auto, everything inside belongs to the one block.
          for (const s of spans.slice(n)) s.owner ??= step.id
          for (const d of decisions.slice(nd)) d.owner ??= step.id
          break
        }
        // Only left in while working out where the paths begin; what follows is reached some other way.
        case 'rejoin':
        case 'stop': st.stopped = true; return
      }
    }
  }
  const st: State = { at: { ...auto.start, speed: 0, dir: auto.start.h }, t: 0, stopped: false }
  walk(plainSteps(p, auto), st, '', true, 0)
  return { spans, decisions, time: st.t, end: st.at, starts, joined, stopped: st.stopped }
}

/** One walk that goes down both sides of every decision, so nothing is left out. Its clock means nothing. */
export const cover = (p: Project, auto: Auto): Run => simulate(p, auto, new Map(), true)

export function childLists(s: Step): Step[][] {
  return s.type === 'if' ? [s.yes, s.no] : s.type === 'repeat' ? [s.steps] : s.type === 'together' ? s.lanes : []
}
export function allSteps(steps: Step[]): Step[] { return steps.flatMap((s) => [s, ...childLists(s).flatMap(allSteps)]) }
const contains = (steps: Step[], id: string) => allSteps(steps).some((s) => s.id === id)
export const hasDrive = (steps: Step[]) => allSteps(steps).some((s) => s.type === 'drive')

/** Where the robot is at a time in the run. */
export function poseAt(spans: Span[], start: StartState, t: number): StartState {
  let at = start
  for (const s of spans) if (s.tr && s.t0 <= t) {
    const e = sampleAt(s.tr, Math.min(t, s.t1) - s.t0)
    at = { x: e.x, y: e.y, h: e.h, speed: t < s.t1 ? e.v : 0, dir: e.dir }
  }
  return at
}

/** This auto's steps plus those of every block it uses. */
export function reachable(p: Project, auto: Auto): Step[] {
  const seen = new Set<string>(), out: Step[] = []
  const add = (a: Auto) => { if (seen.has(a.id)) return; seen.add(a.id); for (const s of allSteps(a.steps)) { out.push(s); if (s.type === 'call') { const b = p.autos.find((q) => q.id === s.block); if (b) add(b) } } }
  add(auto)
  return out
}

export interface Route { choices: Map<string, boolean>; run: Run }
/** Every way the decisions could go, up to 64. */
export function allRoutes(p: Project, auto: Auto): Route[] {
  const ids = [...new Set(reachable(p, auto).filter((s) => (s.type === 'if' || s.type === 'repeat') && needsGuess(s.check)).map((s) => s.id))].slice(0, 6)
  const seen = new Map<string, Route>()
  for (let m = 0; m < 1 << ids.length; m++) {
    const o = new Map(ids.map((id, i) => [id, !(m & (1 << i))]))
    const run = simulate(p, auto, o)
    const used = new Set(run.decisions.map((d) => d.stepId))
    const sig = run.decisions.map((d) => d.stepId + d.result).join()
    if (!seen.has(sig)) seen.set(sig, { choices: new Map([...o].filter(([id]) => used.has(id))), run })
  }
  return [...seen.values()]
}
