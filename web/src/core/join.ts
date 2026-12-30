// Rejoin steps: leave one side of a decision and merge into a drive somewhere else in the auto.
// They are turned into ordinary drives here, so the simulation and the robot need no special case.
import { planDrive, resolveHandles, type StartState, type Trajectory } from './path.ts'
import type { DriveStep, PathPoint, Project, RejoinStep, Step } from './types.ts'

const lanes = (s: Step): Step[][] => (s.type === 'if' ? [s.yes, s.no] : s.type === 'repeat' ? [s.steps] : s.type === 'together' ? s.lanes : [])
const has = (steps: Step[], id: string): boolean => steps.some((s) => s.id === id || lanes(s).some((l) => has(l, id)))
export const hasRejoin = (steps: Step[]): boolean => steps.some((s) => s.type === 'rejoin' || lanes(s).some(hasRejoin))

/** A drive and everything that runs after it. Only looks through decisions, not into loops or side-by-side lanes. */
function from(steps: Step[], id: string): { drive: DriveStep; after: Step[] } | null {
  for (let i = 0; i < steps.length; i++) {
    const s = steps[i], tail = steps.slice(i + 1)
    if (s.id === id && s.type === 'drive') return { drive: s, after: tail }
    if (s.type === 'if') for (const l of [s.yes, s.no]) { const r = from(l, id); if (r) return { drive: r.drive, after: [...r.after, ...tail] } }
  }
  return null
}
/** The list a rejoin may jump within: the whole auto, or the loop or lane it sits in. */
function scopeOf(steps: Step[], id: string): Step[] | null {
  const look = (list: Step[], scope: Step[]): Step[] | null => {
    for (const s of list) {
      if (s.id === id) return scope
      for (const l of lanes(s)) { const r = look(l, s.type === 'if' ? scope : l); if (r) return r }
    }
    return null
  }
  return look(steps, steps)
}
const drivesIn = (steps: Step[]): DriveStep[] => steps.flatMap((s) => (s.type === 'drive' ? [s] : s.type === 'if' ? [...drivesIn(s.yes), ...drivesIn(s.no)] : []))

/** Drives this rejoin can merge into. Going back to one that leads here again would never end. */
export function joinTargets(steps: Step[], id: string): DriveStep[] {
  const scope = scopeOf(steps, id)
  return scope ? drivesIn(scope).filter((d) => d.points.length && !has(from(scope, d.id)!.after, id)) : []
}

/** The rest of a drive from a share of the way along it, entered in the same direction. */
export function joinDrive(p: Project, r: RejoinStep, d: DriveStep, tr: Trajectory, at: StartState, begin: StartState | null): DriveStep {
  const pts: PathPoint[] = [], f = Math.max(0, Math.min(1, r.at)), last = d.points[d.points.length - 1]
  if (tr.spin || (1 - f) * tr.length < 0.05) pts.push({ ...last, in: null, out: null })
  else {
    let i = 1
    while (i < tr.n - 1 && tr.s[i] < f * tr.length) i++
    let seg = 0
    while (tr.anchors[seg + 1] < i) seg++
    const a0 = tr.anchors[seg], part = Math.max(0, Math.min(1, (f * tr.length - tr.s[i - 1]) / Math.max(tr.s[i] - tr.s[i - 1], 1e-9)))
    const u = (i - 1 - a0 + part) / (tr.anchors[seg + 1] - a0)
    const hs = resolveHandles(at, d.startOut, d.points), a = seg ? d.points[seg - 1] : at, e = d.points[seg]
    const mix = (q: number, w: number) => q + (w - q) * u
    // Splitting the curve keeps the shared part exactly the same shape.
    const cut = (k: 'x' | 'y') => {
      const p0 = a[k], p1 = a[k] + hs[seg].out[k], p2 = e[k] + hs[seg].in[k], p3 = e[k]
      const m = mix(p1, p2), r2 = mix(p2, p3), r1 = mix(m, r2), r0 = mix(mix(mix(p0, p1), m), r1)
      return { at: r0, out: r1 - r0, in: r2 - p3 }
    }
    const x = cut('x'), y = cut('y')
    pts.push({ id: r.id, x: x.at, y: y.at, h: d.aim ? null : tr.h[i - 1] + (tr.h[i] - tr.h[i - 1]) * part, in: null, out: { x: x.out, y: y.out }, speed: null, slack: 0, spot: null })
    d.points.slice(seg).forEach((q, j) => pts.push({ ...q, in: j ? hs[seg + j].in : { x: x.in, y: y.in }, out: hs[seg + j + 1]?.out ?? null }))
  }
  const out: DriveStep = { ...d, id: r.id, name: `Rejoin ${d.name}`, points: pts, startOut: null, events: [], zones: [], joins: d.id }
  if (!begin) return out
  // Actions and speed zones past the rejoin spot stay where they are on the field.
  const whole = planDrive(begin, out, p.robot, p.field).length || 1
  const g = (q: number) => Math.max(0, Math.min(1, 1 - ((1 - Math.max(q, f)) * tr.length) / whole))
  out.events = d.events.filter((e) => e.at >= f - 1e-9 || (e.to !== null && e.to > f)).map((e) => ({ ...e, at: g(e.at), to: e.to === null ? null : g(e.to) }))
  out.zones = d.zones.filter((z) => z.to > f).map((z) => ({ ...z, from: g(z.from), to: g(z.to) }))
  return out
}
/** Actions on the target drive that this rejoin misses because it joins after them. */
export const missedEvents = (r: RejoinStep, d: DriveStep) => d.events.filter((e) => e.at < r.at - 1e-9 && (e.to === null || e.to <= r.at))

export const TOO_MANY = 3000
/** Replaces every rejoin with a drive plus whatever follows its target. */
export function expand(steps: Step[], make: (r: RejoinStep, d: DriveStep) => DriveStep | null): Step[] {
  let made = 0
  const go = (list: Step[], scope: Step[], trail: string[]): Step[] => {
    const out: Step[] = []
    for (let i = 0; i < list.length; i++) {
      const s = list[i], tail = list.slice(i + 1)
      if (++made > TOO_MANY) return out
      if (s.type === 'rejoin') {
        const hit = trail.includes(s.id) ? null : from(scope, s.drive), d = hit && make(s, hit.drive)
        if (d) return [...out, d, ...go(hit!.after, scope, [...trail, s.id])]
      } else if (s.type === 'if' && hasRejoin([s])) {
        // One side may skip what comes next, so each side carries its own copy of the rest.
        const next: Step = { ...s, yes: go([...s.yes, ...tail], scope, trail), no: go([...s.no, ...tail], scope, trail) }
        if (s.check.kind === 'canFinish') next.timed = go(s.yes, scope, trail)
        return [...out, next]
      } else if (s.type === 'repeat') out.push({ ...s, steps: go(s.steps, s.steps, []) })
      else if (s.type === 'together') out.push({ ...s, lanes: s.lanes.map((l) => go(l, l, [])) })
      else out.push(s)
    }
    return out
  }
  return go(steps, steps, [])
}
