// "Make it faster": reshapes a drive's curves for the shortest time that stays
// clear of walls. Adaptive pattern search over handle vectors and point slack.
// This is a direct search over smooth curves, not the full optimal-control
// solve Choreo does, which is what lets it finish in a blink.
import { chain, driveCost, PAD, type Cost } from './blend.ts'
import { planDrive, resolveHandles, type StartState } from './path.ts'
import { allRoutes, allSteps, childLists, cover, linksOf } from './flow.ts'
import type { Auto, DriveStep, Field, FieldShape, PathPoint, Pose, Project, Robot, Step, XY } from './types.ts'

export { driveCost }
export interface OptimizeResult { drive: DriveStep; before: number; after: number; evals: number; clear: boolean }
export interface ChainResult { drives: DriveStep[]; before: number; after: number; evals: number; clear: boolean }

export function optimizeDrive(start: StartState, drive: DriveStep, robot: Robot, field: Field, budgetMs = 700): OptimizeResult {
  const { drives, ...r } = optimizeChain(start, [drive], null, robot, field, budgetMs)
  return { drive: drives[0], ...r }
}

/** Drives that run into each other are shaped as one curve. `after` runs next but is left alone. */
export function optimizeChain(start: StartState, list: DriveStep[], after: DriveStep | null, robot: Robot, field: Field, budgetMs = 700): ChainResult {
  const cut = list.map((_, i) => list.slice(0, i).reduce((a, d) => a + d.points.length, 0))
  const drive = { startOut: list[0].startOut, points: list.flatMap((d, i): PathPoint[] => d.points.map((q, j) => (j === d.points.length - 1 && list[i + 1] ? { ...q, out: list[i + 1].startOut } : q))) }
  type Curve = typeof drive
  const split = (c: Curve): DriveStep[] => list.map((d, i) => ({
    ...d, startOut: i ? c.points[cut[i] - 1].out : c.startOut,
    points: c.points.slice(cut[i], cut[i] + d.points.length).map((q, j) => (j === d.points.length - 1 ? { ...q, out: null } : q)),
  }))
  const solo = list.length === 1 && !after
  const measure = (c: Curve): Cost => (solo ? driveCost(start, split(c)[0], robot, field) : chain(start, split(c), after, (s, d) => planDrive(s, d, robot, field), robot, field).total)
  const base = measure(drive)
  const done = (c: Curve, r: Cost, evals: number): ChainResult => ({ drives: split(c), before: base.time, after: r.time, evals, clear: r.hit <= PAD + 1e-6 })
  const chord = drive.points.reduce((a, p, i) => { const q = i ? drive.points[i - 1] : start; return a + Math.hypot(p.x - q.x, p.y - q.y) }, 0)
  if (!drive.points.length || chord < 0.05) return done(drive, base, 1)

  const n = drive.points.length
  const encode = (d: Curve): number[] => {
    const hs = resolveHandles(start, d.startOut, d.points)
    const v = [hs[0].out.x, hs[0].out.y]
    d.points.forEach((_, i) => {
      if (i < n - 1) {
        // Interior: one direction, two lengths, so the curve stays smooth.
        const o = hs[i + 1].out, a = hs[i].in
        v.push(Math.atan2(o.y - a.y, o.x - a.x), Math.hypot(a.x, a.y), Math.hypot(o.x, o.y), 0, 0)
      } else v.push(hs[i].in.x, hs[i].in.y)
    })
    return v
  }
  const decode = (v: number[]): Curve => {
    let k = 2
    return {
      startOut: { x: v[0], y: v[1] },
      points: drive.points.map((p, i) => {
        if (i === n - 1) return { ...p, in: { x: v[k], y: v[k + 1] }, out: null }
        const [ang, li, lo, dx, dy] = v.slice(k, k + 5); k += 5
        const m = Math.hypot(dx, dy), f = m > p.slack ? p.slack / Math.max(m, 1e-9) : 1
        const c = Math.cos(ang), s = Math.sin(ang)
        return { ...p, x: p.x + dx * f, y: p.y + dy * f, in: { x: -c * Math.abs(li), y: -s * Math.abs(li) }, out: { x: c * Math.abs(lo), y: s * Math.abs(lo) } }
      }),
    }
  }
  // While arriving at speed, the robot can't change direction at the start.
  const locked = start.speed > 0.05
  const project = (v: number[]) => {
    if (!locked) return v
    const l = Math.max(0.05, v[0] * Math.cos(start.dir) + v[1] * Math.sin(start.dir))
    v[0] = l * Math.cos(start.dir); v[1] = l * Math.sin(start.dir)
    return v
  }

  let evals = 0
  const t0 = performance.now()
  const search = (seed: Curve) => {
    let v = project(encode(seed)), best = measure(decode(v))
    const step = v.map(() => 0.25)
    while (performance.now() - t0 < budgetMs && Math.max(...step) > 0.004) {
      for (let i = 0; i < v.length; i++) {
        let moved = false
        for (const sgn of [1, -1]) {
          const c = [...v]; c[i] += sgn * step[i]; project(c)
          const r = measure(decode(c)); evals++
          if (r.cost < best.cost - 1e-5) { v = c; best = r; moved = true; break }
        }
        step[i] = moved ? Math.min(step[i] * 1.6, 0.8) : step[i] * 0.5
      }
    }
    return { d: decode(v), r: best }
  }
  const auto: Curve = { startOut: null, points: drive.points.map((p) => ({ ...p, in: null, out: null })) }
  let best = { d: drive, r: base }
  for (const seed of [drive, auto]) { const r = search(seed); if (r.r.cost < best.r.cost) best = r }
  // Shake the best answer a few times to escape dead ends. Fixed seed: same input, same result.
  let rnd = 12345
  const rand = () => { rnd = (rnd * 1103515245 + 12345) & 0x7fffffff; return rnd / 0x7fffffff - 0.5 }
  for (let i = 0; i < 6 && performance.now() - t0 < budgetMs; i++) {
    const r = search(decode(project(encode(best.d).map((q) => q + rand() * 0.9))))
    if (r.r.cost < best.r.cost - 1e-4) best = r
  }
  // Moving a point spends its slack, so repeated runs can't creep away.
  const d = { ...best.d, points: best.d.points.map((p, i) => {
    const o = drive.points[i], used = Math.hypot(p.x - o.x, p.y - o.y)
    return { ...p, slack: Math.max(0, Math.round((o.slack - used) * 1000) / 1000) }
  }) }
  return done(d, best.r, evals)
}

const nextTo = (steps: Step[], id: string): Step | undefined => {
  for (const [i, s] of steps.entries()) {
    if (s.id === id) return steps[i + 1]
    for (const l of childLists(s)) { const r = nextTo(l, id); if (r) return r }
  }
}
/** The drives this one runs into, starting with it, and one more after those that something else shares. */
export function chainFrom(p: Project, auto: Auto, first: DriveStep): { list: DriveStep[]; after: DriveStep | null } {
  const links = linksOf(p, auto), list: DriveStep[] = []
  let d = first
  for (;;) {
    const link = links.get(d.id), next = nextTo(auto.steps, d.id)
    if (!link || link.speed <= 0) { list.push(d); return { list, after: null } }
    list.push({ ...d, points: link.drive.points })
    if (next?.type !== 'drive' || next.id !== link.next.id) return { list, after: link.next }
    d = next
  }
}
/** The whole run of joined drives this one is part of. */
export function chainWith(p: Project, auto: Auto, id: string) {
  for (const s of allSteps(auto.steps)) if (s.type === 'drive') { const c = chainFrom(p, auto, s); if (c.list.some((d) => d.id === id)) return c }
  return null
}

/** Optimizes every drive in order, each from where the one before it leaves the robot. */
export function optimizeAuto(p: Project, auto: Auto, msPerDrive = 300): { auto: Auto; saved: number; blocked: string[] } {
  let cur = structuredClone(auto), saved = 0
  const blocked: string[] = [], done = new Set<string>()
  for (const s of allSteps(auto.steps)) {
    if (s.type !== 'drive' || done.has(s.id)) continue
    const start = allRoutes(p, cur).map((r) => r.run.starts.get(s.id)).find(Boolean) ?? cover(p, cur).starts.get(s.id)
    if (!start) continue
    const c = chainFrom(p, cur, allSteps(cur.steps).find((q) => q.id === s.id) as DriveStep)
    const r = optimizeChain(start, c.list, c.after, p.robot, p.field, msPerDrive * c.list.length)
    if (!r.clear) blocked.push(s.id)
    saved += r.before - r.after
    for (const d of r.drives) { done.add(d.id); cur = { ...cur, steps: replaceStep(cur.steps, d) } }
  }
  return { auto: cur, saved, blocked }
}
export function replaceStep(steps: Step[], next: Step): Step[] {
  return steps.map((s) => {
    if (s.id === next.id) return next
    if (!childLists(s).length) return s
    if (s.type === 'if') return { ...s, yes: replaceStep(s.yes, next), no: replaceStep(s.no, next) }
    if (s.type === 'repeat') return { ...s, steps: replaceStep(s.steps, next) }
    if (s.type === 'together') return { ...s, lanes: s.lanes.map((l) => replaceStep(l, next)) }
    return s
  })
}

/** Shortest set of in-between points that gets around the walls, or null if none is needed or found. */
export function routeAround(from: Pose, to: XY, robot: Robot, field: Field): XY[] | null {
  const r = Math.hypot(robot.length, robot.width) / 2 + 0.03
  const walls = field.shapes.filter((s) => s.kind === 'wall')
  const crosses = (z: FieldShape, a: XY, b: XY, m: number) => {
    let t0 = 0, t1 = 1
    for (const [p, d, lo, hi] of [[a.x, b.x - a.x, z.x - z.w / 2 - m, z.x + z.w / 2 + m], [a.y, b.y - a.y, z.y - z.h / 2 - m, z.y + z.h / 2 + m]]) {
      if (Math.abs(d) < 1e-9) { if (p <= lo || p >= hi) return false; continue }
      const u = (lo - p) / d, v = (hi - p) / d
      t0 = Math.max(t0, Math.min(u, v)); t1 = Math.min(t1, Math.max(u, v))
      if (t0 >= t1) return false
    }
    return true
  }
  const inside = (z: FieldShape, p: XY) => Math.abs(p.x - z.x) < z.w / 2 + r && Math.abs(p.y - z.y) < z.h / 2 + r
  // Ends may legitimately sit close to a wall (scoring), so ignore those walls' padding there.
  const free = (a: XY, b: XY) => walls.every((z) => !crosses(z, a, b, inside(z, a) || inside(z, b) ? 0.05 : r - 0.005))
  if (free(from, to)) return null
  const nodes: XY[] = [from, to]
  for (const z of walls) for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    const p = { x: z.x + sx * (z.w / 2 + r), y: z.y + sy * (z.h / 2 + r) }
    if (p.x > r && p.y > r && p.x < field.length - r && p.y < field.width - r && !walls.some((q) => q !== z && Math.abs(p.x - q.x) < q.w / 2 + r - 0.01 && Math.abs(p.y - q.y) < q.h / 2 + r - 0.01)) nodes.push(p)
  }
  const dist = nodes.map(() => Infinity), prev = nodes.map(() => -1), seen = nodes.map(() => false)
  dist[0] = 0
  for (;;) {
    let i = -1
    for (let j = 0; j < nodes.length; j++) if (!seen[j] && dist[j] < Infinity && (i < 0 || dist[j] < dist[i])) i = j
    if (i < 0) return null
    if (i === 1) break
    seen[i] = true
    for (let j = 1; j < nodes.length; j++) {
      const d = dist[i] + Math.hypot(nodes[j].x - nodes[i].x, nodes[j].y - nodes[i].y)
      if (!seen[j] && d < dist[j] && free(nodes[i], nodes[j])) { dist[j] = d; prev[j] = i }
    }
  }
  const out: XY[] = []
  for (let i = prev[1]; i > 0; i = prev[i]) out.unshift({ x: nodes[i].x, y: nodes[i].y })
  return out
}
