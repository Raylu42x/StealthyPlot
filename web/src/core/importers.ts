// Turns other planners' files into ordinary autos: PathPlanner (.path, .auto), Choreo (.traj, .chor)
// and BLine (.json). The shape, headings, events and limits come across. Timing does not: StealthyPlot
// plans its own speeds. See docs/decisions.md.
import { childLists } from './flow.ts'
import { wrap } from './path.ts'
import { uid, type Action, type Auto, type DriveStep, type PathEvent, type PathPoint, type PathZone, type Pose, type Project, type Robot, type Step, type XY } from './types.ts'

export interface SourceFile { name: string; text: string }
export interface Imported {
  autos: Auto[]
  /** ones the project didn't have yet */
  actions: Action[]
  /** what the files say about the robot */
  robot: Partial<Robot>
  /** things that could not be carried over, in plain words */
  notes: string[]
}

/** Picks out what might be a path file, so a whole folder can be chosen. */
export const looksImportable = (name: string) => /\.(path|auto|traj|chor|json)$/i.test(name) && !/(^|\/)(node_modules|build|bin|\.[^/]+)\//.test(name)

// ---- reading ----
type Obj = Record<string, any>
const isObj = (v: unknown): v is Obj => typeof v === 'object' && v !== null && !Array.isArray(v)
const obj = (v: unknown): Obj => (isObj(v) ? v : {})
const list = (v: unknown): any[] => (Array.isArray(v) ? v : [])
/** Choreo writes some numbers as { exp: "2 m", val: 2 }. */
const maybe = (v: unknown): number | null => { const n = isObj(v) ? v.val : v; return typeof n === 'number' && Number.isFinite(n) ? n : null }
const num = (v: unknown, what: string): number => { const n = maybe(v); if (n === null) throw new Error(`${what} is missing`); return n }
const text = (v: unknown) => (typeof v === 'string' ? v : '')
const RAD = Math.PI / 180
const base = (path: string) => path.split(/[\\/]/).pop()!.replace(/\.[^.]+$/, '')
const sub = (a: XY, b: XY): XY => ({ x: a.x - b.x, y: a.y - b.y })
const mix = (a: XY, b: XY, t: number): XY => ({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t })
const gap = (a: XY, b: XY) => Math.hypot(a.x - b.x, a.y - b.y)

// ---- curves ----
/** Handles are absolute here. */
interface Node extends XY { in: XY; out: XY; h: number | null }
const node = (p: XY, h: number | null = null): Node => ({ x: p.x, y: p.y, in: { x: p.x, y: p.y }, out: { x: p.x, y: p.y }, h })

/** A chain of cubic curves. Position 1.5 is halfway along the second one, by curve parameter. */
class Curve {
  nodes: Node[]
  private table: number[][]
  private total = 0
  constructor(nodes: Node[]) {
    this.nodes = nodes
    this.table = nodes.slice(1).map((_, i) => {
      const row = [this.total]; let last: XY = nodes[i]
      for (let k = 1; k <= 50; k++) { const q = this.at(i + k / 50); this.total += gap(last, q); row.push(this.total); last = q }
      return row
    })
  }
  get end() { return this.nodes.length - 1 }
  private seg(pos: number): [number, number] { const p = Math.max(0, Math.min(this.end, pos)), i = Math.min(this.end - 1, Math.floor(p)); return [i, p - i] }
  at(pos: number): XY {
    const [i, t] = this.seg(pos), a = this.nodes[i], b = this.nodes[i + 1], u = 1 - t
    const f = (k: 'x' | 'y') => u * u * u * a[k] + 3 * u * u * t * a.out[k] + 3 * u * t * t * b.in[k] + t * t * t * b[k]
    return { x: f('x'), y: f('y') }
  }
  /** Position to share of the distance, 0 to 1. */
  share(pos: number) {
    if (this.total < 1e-6) return 0
    const [i, t] = this.seg(pos), k = Math.min(49, Math.floor(t * 50))
    return (this.table[i][k] + (this.table[i][k + 1] - this.table[i][k]) * (t * 50 - k)) / this.total
  }
  length() { return this.total }
  nearest(p: XY, from = 0, to = this.end) {
    let best = from, d = Infinity
    for (let k = 0; k <= 200; k++) { const q = from + ((to - from) * k) / 200, e = gap(this.at(q), p); if (e < d) { d = e; best = q } }
    return best
  }
  /** Same shape, with a heading at each of these positions. New points are only added where there isn't one. */
  withHeadings(want: { pos: number; h: number }[]): Curve {
    const nodes = this.nodes.map((n) => ({ ...n }))
    const cuts: { pos: number; h: number }[] = []
    for (const w of want) {
      const near = Math.round(w.pos)
      if (near >= 0 && near <= this.end && gap(this.at(w.pos), nodes[near]) < 0.05) nodes[near].h = w.h
      else if (w.pos > 0 && w.pos < this.end) cuts.push(w)
    }
    const out: Node[] = [nodes[0]]
    for (let i = 0; i < this.end; i++) {
      let a = out[out.length - 1], done = 0
      const b = nodes[i + 1]
      for (const c of cuts.filter((q) => Math.floor(q.pos) === i).sort((q, r) => q.pos - r.pos)) {
        const t = (c.pos - i - done) / (1 - done)
        if (t < 1e-3) { a.h = c.h; continue }
        const p = mix(a, a.out, t), q = mix(a.out, b.in, t), r = mix(b.in, b, t), s = mix(p, q, t), u = mix(q, r, t), m = mix(s, u, t)
        a.out = p; b.in = r
        a = { ...m, in: s, out: u, h: c.h }
        out.push(a); done = c.pos - i
      }
      out.push(b)
    }
    return new Curve(out)
  }
}

interface Piece { name: string; curve: Curve; startH: number | null; endSpeed: number; maxSpeed: number | null; maxAccel: number | null; aim: DriveStep['aim']; events: PathEvent[]; zones: PathZone[] }
const zone = (from: number, to: number, maxSpeed: number | null, maxAccel: number | null, maxSpin: number | null): PathZone[] =>
  to - from > 1e-3 && (maxSpeed !== null || maxAccel !== null || maxSpin !== null) ? [{ id: uid(), from: Math.max(0, from), to: Math.min(1, to), maxSpeed, maxAccel, maxSpin }] : []
const positive = (v: number | null) => (v !== null && v > 0 ? v : null)

/** Adds a piece after whatever the robot was doing. `at` is where it is now, or null at the very start. */
function toDrive(piece: Piece, at: Pose | null): { step: DriveStep; end: Pose; start: Pose } {
  const n = piece.curve.nodes, first = n[0], jump = at ? gap(at, first) : 0, L = piece.curve.length()
  const point = (q: Node, i: number): PathPoint => ({ id: uid(), x: q.x, y: q.y, h: q.h, in: sub(q.in, q), out: i === n.length - 1 ? null : sub(q.out, q), speed: null, slack: i === n.length - 1 ? 0 : 0.15, spot: null })
  const points = n.slice(1).map((q, i) => point(q, i + 1))
  let startOut: XY | null = sub(first.out, first), { events, zones } = piece
  if (jump > 0.05) {
    // It starts somewhere else, so drive there first. Everything along the path moves over to match.
    const s = (v: number) => (jump + v * L) / (jump + L)
    points.unshift({ ...point(first, 0), h: piece.startH, in: null })
    startOut = null
    events = events.map((e) => ({ ...e, at: s(e.at), to: e.to === null ? null : s(e.to) }))
    zones = zones.map((z) => ({ ...z, from: s(z.from), to: s(z.to) }))
  }
  const last = n[n.length - 1], heads = [piece.startH ?? at?.h ?? n.find((q) => q.h !== null)?.h ?? 0, ...n.slice(1).flatMap((q) => (q.h === null ? [] : [q.h]))]
  return {
    step: { id: uid(), type: 'drive', name: piece.name, points, startOut, endSpeed: piece.endSpeed, maxSpeed: piece.maxSpeed, maxAccel: piece.maxAccel, aim: piece.aim, events, zones, reroute: true, patience: 1 },
    start: { x: first.x, y: first.y, h: heads[0] },
    end: { x: last.x, y: last.y, h: heads[heads.length - 1] },
  }
}

// ---- actions ----
const key = (s: string) => s.toLowerCase().replace(/[^a-z0-9]/g, '')
const COLORS = ['#4cc38a', '#f5a524', '#b18cff', '#3ac9c4', '#ff7ad9', '#ffd84d']
class Actions {
  added: Action[] = []
  private known: Action[]
  constructor(known: Action[]) { this.known = known }
  id(name: string) {
    const all = [...this.known, ...this.added], k = key(name) || 'action', found = all.find((a) => key(a.name) === k)
    if (found) return found.id
    const words = name.replace(/([a-z0-9])([A-Z])/g, '$1 $2').split(/[^A-Za-z0-9]+/).filter(Boolean)
    let call = words.map((w, i) => (i ? w[0].toUpperCase() + w.slice(1).toLowerCase() : w.toLowerCase())).join('') || 'action'
    if (!/^[a-z]/.test(call) || JAVA.has(call)) call = 'run' + call[0].toUpperCase() + call.slice(1)
    let n = 2; const plain = call
    while (all.some((a) => a.fn?.call === `functions.${call}`)) call = plain + n++
    const a: Action = { id: uid(), name: name.trim() || 'Action', color: COLORS[all.length % COLORS.length], kind: 'function', seconds: 1, fn: { call: `functions.${call}`, returns: 'command', params: [] }, args: [] }
    this.added.push(a)
    return a.id
  }
}
const JAVA = new Set('abstract assert boolean break byte case catch char class const continue default do double else enum extends final finally float for goto if implements import instanceof int interface long native new package private protected public return short static strictfp super switch synchronized this throw throws transient try void volatile while true false null var record yield'.split(' '))

/** Every named command inside a command tree. Both PathPlanner and Choreo write them this way. */
function namesIn(cmd: unknown): string[] {
  const c = obj(cmd), d = obj(c.data)
  if (c.type === 'named') return text(d.name) ? [d.name] : []
  return list(d.commands).flatMap(namesIn)
}
const hasWait = (cmd: unknown): boolean => { const c = obj(cmd); return c.type === 'wait' || list(obj(c.data).commands).some(hasWait) }

// ---- PathPlanner ----
function pathPlannerPath(name: string, d: Obj, defaults: Obj | null, act: Actions, notes: Set<string>): Piece {
  const raw = list(d.waypoints)
  if (raw.length < 2) throw new Error('it has fewer than two points')
  const xy = (v: unknown, what: string): XY => ({ x: num(obj(v).x, what), y: num(obj(v).y, what) })
  let curve = new Curve(raw.map((w, i) => { const a = xy(w.anchor, `point ${i + 1}`); return { ...a, in: isObj(w.prevControl) ? xy(w.prevControl, 'a curve handle') : a, out: isObj(w.nextControl) ? xy(w.nextControl, 'a curve handle') : a, h: null } }))
  const flat = curve, end = curve.end, share = (pos: number) => flat.share(pos)
  const startH = maybe(obj(d.idealStartingState).rotation) ?? maybe(obj(d.previewStartingState).rotation)
  const heads = list(d.rotationTargets).map((r) => ({ pos: num(r.waypointRelativePos, 'a rotation position'), h: num(r.rotationDegrees, 'a rotation') * RAD }))
  let aim: DriveStep['aim'] = null
  for (const z of list(d.pointTowardsZones)) {
    const spot = xy(z.fieldPosition, 'a point-towards spot'), offset = (maybe(z.rotationOffset) ?? 0) * RAD, from = maybe(z.minWaypointRelativePos) ?? 0, to = maybe(z.maxWaypointRelativePos) ?? end
    if (share(from) < 0.02 && share(to) > 0.98) { aim = { ...spot, offset }; continue }
    // Only part of the way: pin the heading often enough that it stays on the spot.
    const n = Math.max(1, Math.ceil(((share(to) - share(from)) * flat.length()) / 0.75))
    for (let i = heads.length - 1; i >= 0; i--) if (heads[i].pos >= from && heads[i].pos <= to) heads.splice(i, 1)
    for (let i = 0; i <= n; i++) { const pos = from + ((to - from) * i) / n, q = flat.at(pos); heads.push({ pos, h: Math.atan2(spot.y - q.y, spot.x - q.x) + offset }) }
  }
  const goal = maybe(obj(d.goalEndState).rotation)
  if (goal !== null) heads.push({ pos: end, h: goal * RAD })
  curve = curve.withHeadings(heads.filter((q) => q.pos > 1e-6))
  const limits = (c: Obj) => { const spin = maybe(c.maxAngularVelocity); return [positive(maybe(c.maxVelocity)), positive(maybe(c.maxAcceleration)), spin !== null && spin > 0 && spin < 540 ? spin * RAD : null] as const }
  const g = d.useDefaultConstraints && defaults ? { maxVelocity: defaults.defaultMaxVel, maxAcceleration: defaults.defaultMaxAccel, maxAngularVelocity: defaults.defaultMaxAngVel } : obj(d.globalConstraints)
  const [maxSpeed, maxAccel, spin] = g.unlimited ? [null, null, null] : limits(g)
  const events: PathEvent[] = list(d.eventMarkers).flatMap((m) => {
    const names = isObj(m.command) ? namesIn(m.command) : text(m.name) ? [text(m.name)] : []
    if (hasWait(m.command)) notes.add(`"${name}": the marker "${text(m.name)}" had a wait inside it, which was left out.`)
    const to = maybe(m.endWaypointRelativePos)
    return names.map((q) => ({ id: uid(), action: act.id(q), at: share(num(m.waypointRelativePos, 'a marker position')), to: to === null ? null : share(to) }))
  })
  return { name, curve, startH: startH === null ? null : startH * RAD, endSpeed: Math.max(0, maybe(obj(d.goalEndState).velocity) ?? 0), maxSpeed, maxAccel, aim, events,
    zones: [...zone(0, 1, null, null, spin), ...list(d.constraintZones).flatMap((z) => { const c = obj(z.constraints); return c.unlimited ? [] : zone(share(maybe(z.minWaypointRelativePos) ?? 0), share(maybe(z.maxWaypointRelativePos) ?? end), ...limits(c)) })] }
}

/** Runs through a PathPlanner auto's commands. */
function pathPlannerAuto(name: string, d: Obj, find: (path: string) => Piece[] | null, p: Project, act: Actions, notes: Set<string>): Auto | null {
  let start: Pose | null = null, at: Pose | null = null, missing = 0
  const run = (cmd: unknown): Step[] => {
    const c = obj(cmd), data = obj(c.data), inner = list(data.commands)
    switch (c.type) {
      case 'sequential': return inner.flatMap(run)
      case 'path': {
        const pieces = find(text(data.pathName))
        if (!pieces) { missing++; notes.add(`"${name}" uses the path "${text(data.pathName)}", which wasn't among the files. Pick it too.`); return [] }
        return pieces.map((q) => { const r = toDrive(q, at); start ??= r.start; at = r.end; return r.step })
      }
      case 'wait': return [{ id: uid(), type: 'wait', seconds: Math.max(0, maybe(data.waitTime) ?? 0) }]
      case 'named': return [{ id: uid(), type: 'action', action: act.id(text(data.name)), wait: true, timeout: null }]
      case 'parallel': case 'race': case 'deadline': {
        const lanes = inner.map((q) => run(q)).filter((l) => l.length)
        if (lanes.length < 2) return lanes.flat()
        // A deadline ends with its first command. Waiting out the auto keeps the others from ending it early.
        if (c.type === 'deadline') lanes.slice(1).forEach((l) => l.push({ id: uid(), type: 'wait', seconds: p.autoSeconds }))
        return [{ id: uid(), type: 'together', lanes, until: c.type === 'parallel' ? 'all' : 'first' }]
      }
      default: if (c.type) notes.add(`"${name}" has a "${text(c.type)}" command, which was left out.`); return []
    }
  }
  const steps = run(d.command)
  if (missing && !start) return null
  return steps.length ? { id: uid(), name, start: start ?? { x: 2, y: 2, h: 0 }, steps } : null
}

// ---- Choreo ----
interface Sample extends XY { t: number; h: number; speed: number }
/** One curve through recorded samples, split until it stays close to them. */
function fit(s: Sample[], a: number, b: number, way: (i: number) => XY): Node[] {
  const A = s[a], B = s[b], ta = way(a), tb = way(b), n = b - a
  const u = [0]
  for (let i = a + 1; i <= b; i++) u.push(u[u.length - 1] + gap(s[i], s[i - 1]))
  const L = u[u.length - 1]
  // Least squares for how long the two handles are
  let c00 = 0, c01 = 0, c11 = 0, x0 = 0, x1 = 0
  for (let i = 1; i < n; i++) {
    const t = u[i] / L, v = 1 - t, b1 = 3 * v * v * t, b2 = 3 * v * t * t, w0 = v * v * v + b1, w1 = t * t * t + b2
    const p = { x: ta.x * b1, y: ta.y * b1 }, q = { x: -tb.x * b2, y: -tb.y * b2 }, r = { x: s[a + i].x - A.x * w0 - B.x * w1, y: s[a + i].y - A.y * w0 - B.y * w1 }
    c00 += p.x * p.x + p.y * p.y; c01 += p.x * q.x + p.y * q.y; c11 += q.x * q.x + q.y * q.y
    x0 += p.x * r.x + p.y * r.y; x1 += q.x * r.x + q.y * r.y
  }
  const det = c00 * c11 - c01 * c01
  let l0 = det > 1e-12 ? (x0 * c11 - x1 * c01) / det : L / 3, l1 = det > 1e-12 ? (x1 * c00 - x0 * c01) / det : L / 3
  if (!(l0 > 0.05 * L && l0 < L)) l0 = L / 3
  if (!(l1 > 0.05 * L && l1 < L)) l1 = L / 3
  const na: Node = { ...node(A, A.h), out: { x: A.x + ta.x * l0, y: A.y + ta.y * l0 } }, nb: Node = { ...node(B, B.h), in: { x: B.x - tb.x * l1, y: B.y - tb.y * l1 } }
  if (n >= 6) {
    const curve = new Curve([na, nb])
    let worst = 0
    for (let i = 1; i < n; i++) worst = Math.max(worst, gap(curve.at(curve.nearest(s[a + i])), s[a + i]), Math.abs(wrap(s[a + i].h - A.h - wrap(B.h - A.h) * smooth(u[i] / L))) / 4)
    if (worst > 0.04) {
      const m = a + Math.max(2, Math.min(n - 2, u.findIndex((q) => q >= L / 2))), left = fit(s, a, m, way), right = fit(s, m, b, way)
      return [...left.slice(0, -1), { ...left[left.length - 1], out: right[0].out }, ...right.slice(1)]
    }
  }
  return [na, nb]
}
const smooth = (t: number) => t * t * (3 - 2 * t)

function choreo(name: string, d: Obj, act: Actions, notes: Set<string>): Piece[] {
  const tr = obj(d.trajectory), snap = isObj(d.snapshot) ? d.snapshot : obj(d.params)
  const raw = list(tr.samples ?? d.samples).flat()
  const samples = raw.map((q: Obj): Sample => ({ x: num(q.x, 'a sample'), y: num(q.y, 'a sample'), h: maybe(q.heading) ?? 0, t: num(q.t ?? q.timestamp, 'a sample time'), speed: 'vl' in q ? Math.abs((maybe(q.vl)! + (maybe(q.vr) ?? 0)) / 2) : Math.hypot(maybe(q.vx ?? q.velocityX) ?? 0, maybe(q.vy ?? q.velocityY) ?? 0) }))
  if (samples.length < 2) {
    const w = list(snap.waypoints)
    if (w.length < 2) throw new Error('it has no path in it yet. Generate it in Choreo first')
    notes.add(`"${name}" was never generated in Choreo, so its curves are StealthyPlot's own.`)
    const pts = w.map((q, i) => ({ x: num(q.x, `point ${i + 1}`), y: num(q.y, `point ${i + 1}`), h: maybe(q.heading) }))
    const nodes = pts.map((q, i): Node => { const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)], m = gap(a, b) || 1, dir = { x: (b.x - a.x) / m, y: (b.y - a.y) / m }, din = 0.38 * gap(a, q), out = 0.38 * gap(q, b); return { x: q.x, y: q.y, h: q.h, in: { x: q.x - dir.x * din, y: q.y - dir.y * din }, out: { x: q.x + dir.x * out, y: q.y + dir.y * out } } })
    return [{ name, curve: new Curve(nodes), startH: pts[0].h, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [] }]
  }
  const lastI = samples.length - 1, index = (t: number) => { let b = 0; samples.forEach((s, i) => { if (Math.abs(s.t - t) < Math.abs(samples[b].t - t)) b = i }); return b }
  const times = list(tr.waypoints).map(maybe).filter((t): t is number => t !== null)
  // New drives start at Choreo's splits and wherever it stops.
  const cuts = new Set([0, lastI, ...list(tr.splits).map((i) => maybe(i) ?? 0).filter((i) => i > 0 && i < lastI)])
  for (let i = 1; i < lastI; i++) if (samples[i].speed < 0.03 && (samples[i - 1].speed >= 0.03 || samples[i + 1].speed >= 0.03)) cuts.add(i)
  const at = [...cuts].sort((a, b) => a - b), marks = times.map(index), pieces: Piece[] = [], spans: [number, number][] = []
  for (let k = 0; k + 1 < at.length; k++) {
    const a = at[k], b = at[k + 1]
    let L = 0
    const run = [0]
    for (let i = a + 1; i <= b; i++) run.push(L += gap(samples[i], samples[i - 1]))
    const A = samples[a], B = samples[b], blank = { startH: A.h, endSpeed: B.speed > 0.1 && b < lastI ? B.speed : 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [] }
    if (L < 0.03) {
      if (Math.abs(wrap(B.h - A.h)) > 2 * RAD) { pieces.push({ ...blank, name, curve: new Curve([node(A, A.h), node(A, B.h)]) }); spans.push([a, b]) }
      continue
    }
    const way = (i: number): XY => {
      let i0 = i, i1 = i
      while (gap(samples[i0], samples[i1]) < 0.02 && (i0 > a || i1 < b)) { i0 = Math.max(a, i0 - 1); i1 = Math.min(b, i1 + 1) }
      const m = gap(samples[i0], samples[i1]) || 1
      return { x: (samples[i1].x - samples[i0].x) / m, y: (samples[i1].y - samples[i0].y) / m }
    }
    const far = (i: number, j: number) => run[j - a] - run[i - a] > 0.05
    const stops = [a]
    for (const m of marks) if (m > a && m < b && far(stops[stops.length - 1], m) && far(m, b)) stops.push(m)
    stops.push(b)
    const nodes = stops.slice(1).reduce<Node[]>((all, e, i) => { const f = fit(samples, stops[i], e, way); return all.length ? [...all.slice(0, -1), { ...all[all.length - 1], out: f[0].out }, ...f.slice(1)] : f }, [])
    pieces.push({ ...blank, name, curve: new Curve(nodes) }); spans.push([a, b])
  }
  if (pieces.length > 1) pieces.forEach((q, i) => { q.name = `${name} ${i + 1}` })
  /** Time to a share of one piece's distance. */
  const share = (t: number, [a, b]: [number, number]) => {
    let before = 0, all = 0
    for (let i = a + 1; i <= b; i++) { const l = gap(samples[i], samples[i - 1]), q = (t - samples[i - 1].t) / Math.max(1e-9, samples[i].t - samples[i - 1].t); all += l; before += l * Math.max(0, Math.min(1, q)) }
    return all ? before / all : 0
  }
  for (const e of list(d.events ?? d.eventMarkers)) {
    const f = obj(e.from), t = maybe(f.targetTimestamp) ?? (maybe(f.target) !== null ? times[maybe(f.target)!] : undefined) ?? maybe(e.timestamp)
    const names = isObj(e.event) ? namesIn(e.event) : text(e.name) ? [text(e.name)] : []
    if (t === undefined || t === null) { if (names.length) notes.add(`"${name}": the event "${text(e.name) || names[0]}" has no time yet, so it was left out.`); continue }
    if (hasWait(e.event)) notes.add(`"${name}": the event "${text(e.name)}" had a wait inside it, which was left out.`)
    const when = t + (maybe(f.offset) ?? 0), k = Math.max(0, spans.findIndex(([, b]) => when <= samples[b].t + 1e-6))
    for (const q of names) pieces[k]?.events.push({ id: uid(), action: act.id(q), at: share(when, spans[k]), to: null })
  }
  for (const c of list(snap.constraints)) {
    const data = obj(c.data), props = obj(data.props), where = (v: unknown) => (v === 'first' ? 0 : v === 'last' ? times.length - 1 : maybe(v))
    if (c.enabled === false || !/^Max(Velocity|Acceleration|AngularVelocity)$/.test(text(data.type))) continue
    const i = where(c.from), j = where(c.to), max = positive(maybe(props.max))
    if (i === null || j === null || max === null || times[i] === undefined || times[j] === undefined) continue
    spans.forEach((s, k) => pieces[k].zones.push(...zone(share(times[i], s), share(times[j], s), data.type === 'MaxVelocity' ? max : null, data.type === 'MaxAcceleration' ? max : null, data.type === 'MaxAngularVelocity' ? max : null)))
  }
  return pieces
}
function choreoRobot(c: Obj): Partial<Robot> {
  const b = obj(c.bumper), front = maybe(b.front), back = maybe(b.back), side = maybe(b.side), v = maybe(c.vmax), g = maybe(c.gearing), r = maybe(c.radius), mass = positive(maybe(c.mass))
  return { ...(front !== null && back !== null ? { length: front + back } : {}), ...(side !== null ? { width: 2 * side } : {}), ...(v && g && r ? { topSpeed: (v / g) * r } : {}), ...(mass ? { mass } : {}) }
}

// ---- BLine ----
function bline(name: string, d: Obj, handoff: number, act: Actions): Piece {
  const corners: { p: XY; r: number }[] = [], heads: { seg: number; t: number; h: number }[] = [], marks: { seg: number; t: number; name: string }[] = []
  for (const e of list(d.path_elements)) {
    const way = e.type === 'waypoint' ? obj(e.translation_target) : e, turn = e.type === 'waypoint' ? obj(e.rotation_target) : e
    if (e.type === 'translation' || e.type === 'waypoint') {
      corners.push({ p: { x: num(way.x_meters, 'a point'), y: num(way.y_meters, 'a point') }, r: positive(maybe(way.intermediate_handoff_radius_meters)) ?? handoff })
      const h = e.type === 'waypoint' ? maybe(turn.rotation_radians) : null
      if (h !== null) heads.push({ seg: corners.length - 2, t: 1, h })
    } else if (e.type === 'rotation') heads.push({ seg: corners.length - 1, t: maybe(e.t_ratio) ?? 0.5, h: num(e.rotation_radians, 'a rotation') })
    else if (e.type === 'event_trigger' && text(e.lib_key)) marks.push({ seg: corners.length - 1, t: maybe(e.t_ratio) ?? 0.5, name: e.lib_key })
  }
  if (corners.length < 2) throw new Error('it has fewer than two points')
  // BLine drives straight at a point, then turns for the next once it is within the handoff radius.
  const nodes: Node[] = [node(corners[0].p)], place = [0]
  for (let i = 1; i < corners.length - 1; i++) {
    const c = corners[i], a = corners[i - 1].p, b = corners[i + 1].p, la = gap(a, c.p), lb = gap(b, c.p), r = Math.min(c.r, 0.45 * la, 0.45 * lb)
    if (r < 0.02) { nodes.push(node(c.p)); place.push(nodes.length - 1); continue }
    const p = mix(c.p, a, r / la), q = mix(c.p, b, r / lb)
    nodes.push({ ...node(p), out: mix(p, c.p, 0.55) }, { ...node(q), in: mix(q, c.p, 0.55) }); place.push(nodes.length - 1.5)
  }
  nodes.push(node(corners[corners.length - 1].p)); place.push(nodes.length - 1)
  // The straight parts need handles along them, or the planner would round them off.
  for (let i = 0; i + 1 < nodes.length; i++) { const a = nodes[i], b = nodes[i + 1]; if (gap(a.out, a) < 1e-9 && gap(b.in, b) < 1e-9) { a.out = mix(a, b, 0.33); b.in = mix(a, b, 0.67) } }
  const curve = new Curve(nodes), end = corners.length - 1
  const pos = (seg: number, t: number) => { const s = Math.max(0, Math.min(end - 1, seg)), u = seg < 0 ? 0 : Math.max(0, Math.min(1, t)); return u === 0 ? place[s] : u === 1 ? place[s + 1] : curve.nearest(mix(corners[s].p, corners[s + 1].p, u), place[s], place[s + 1]) }
  const want = heads.map((q) => ({ pos: pos(q.seg, q.t), h: q.h })), k = { ...obj(d.kinematic_constraints), ...d, ...obj(d.constraints) }
  /** Limits are numbered by the point being driven to, counting from 0. */
  const ranged = (field: string): { max: number; from: number; to: number }[] => {
    const v = k[field], one = positive(maybe(v))
    if (one !== null) return [{ max: one, from: 0, to: 1 }]
    return list(v).flatMap((q) => { const max = positive(maybe(q.value)); return max === null ? [] : [{ max, from: curve.share(pos((maybe(q.start_ordinal) ?? 0) - 1, 0)), to: curve.share(pos((maybe(q.end_ordinal) ?? end) - 1, 1)) }] })
  }
  const last = want.filter((q) => q.pos >= curve.end - 1e-6).pop() ?? want[want.length - 1]
  return { name, curve: curve.withHeadings([...want.filter((q) => q.pos > 1e-6), ...(last ? [{ pos: curve.end, h: last.h }] : [])]), startH: want.find((q) => q.pos <= 1e-6)?.h ?? null, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null,
    events: marks.map((m) => ({ id: uid(), action: act.id(m.name), at: curve.share(pos(m.seg, m.t)), to: null })),
    zones: [...ranged('max_velocity_meters_per_sec').flatMap((q) => zone(q.from, q.to, q.max, null, null)), ...ranged('max_acceleration_meters_per_sec2').flatMap((q) => zone(q.from, q.to, null, q.max, null))] }
}

// ---- everything together ----
export function importPaths(files: SourceFile[], p: Project): Imported {
  const notes = new Set<string>(), act = new Actions(p.actions), autos: Auto[] = [], used = new Set<string>(), robot: Partial<Robot> = {}
  const read: { name: string; ext: string; d: Obj }[] = []
  let known = 0
  for (const f of files) {
    const ext = f.name.split('.').pop()!.toLowerCase()
    try { read.push({ name: base(f.name), ext, d: obj(JSON.parse(f.text)) }) } catch { if (ext !== 'json') notes.add(`"${base(f.name)}" could not be read. The file is damaged.`) }
  }
  const settings = read.find((f) => f.ext === 'json' && 'robotWidth' in f.d && 'defaultMaxVel' in f.d)?.d ?? null
  if (settings) {
    const set = (k: 'length' | 'width' | 'mass' | 'topSpeed', v: unknown) => { const n = positive(maybe(v)); if (n) robot[k] = n }
    set('length', settings.robotLength); set('width', settings.robotWidth); set('mass', settings.robotMass); set('topSpeed', settings.maxDriveSpeed)
  }
  const lineConfig = read.find((f) => f.ext === 'json' && 'robot_length_meters' in f.d)?.d
  if (lineConfig) for (const [k, v] of [['length', lineConfig.robot_length_meters], ['width', lineConfig.robot_width_meters]] as const) { const n = positive(maybe(v)); if (n) robot[k] = n }
  const handoff = (lineConfig && (positive(maybe(lineConfig.default_intermediate_handoff_radius_meters)) ?? positive(maybe(obj(lineConfig.kinematic_constraints).default_intermediate_handoff_radius_meters)))) || 0.2

  const attempt = <T,>(name: string, fn: () => T): T | null => { try { return fn() } catch (e) { notes.add(`"${name}" was skipped: ${(e as Error).message}.`); return null } }
  const pieces = new Map<string, () => Piece[] | null>()
  const lazy = (name: string, make: () => Piece[]) => { let done: Piece[] | null | undefined; pieces.set(name, () => (done === undefined ? (done = attempt(name.slice(5), make)) : done)) }
  for (const f of read) {
    if (f.ext === 'path') { known++; lazy('path/' + f.name, () => [pathPlannerPath(f.name, f.d, settings, act, notes)]) }
    else if (f.ext === 'traj') { known++; Object.assign(robot, choreoRobot(obj(obj(f.d.trajectory).config)), robot); lazy('traj/' + f.name, () => choreo(f.name, f.d, act, notes)) }
    else if (f.ext === 'chor') { known++; Object.assign(robot, choreoRobot(obj(f.d.config))) }
    else if (Array.isArray(f.d.path_elements)) { known++; lazy('line/' + f.name, () => [bline(f.name, f.d, handoff, act)]) }
  }
  const unique = (name: string) => { let n = name || 'Imported', i = 2; while ([...p.autos, ...autos].some((a) => a.name === n)) n = `${name} ${i++}`; return n }
  for (const f of read.filter((q) => q.ext === 'auto')) {
    known++
    const a = attempt(f.name, () => pathPlannerAuto(f.name, f.d, (path) => {
      if (!f.d.choreoAuto) { used.add('path/' + path); return pieces.get('path/' + path)?.() ?? null }
      const [, whole, part] = /^(.*?)(?:\.(\d+))?$/.exec(path)!, exact = pieces.has('traj/' + path), all = pieces.get('traj/' + (exact ? path : whole))?.()
      used.add('traj/' + (exact ? path : whole))
      return !all ? null : exact || part === undefined ? all : all[+part] ? [all[+part]] : null
    }, p, act, notes))
    if (a) autos.push({ ...a, name: unique(a.name) })
  }
  // Paths no auto uses become autos of their own.
  for (const [k, get] of pieces) {
    if (used.has(k)) continue
    const list = get(); if (!list?.length) continue
    let at: Pose | null = null, start: Pose | null = null
    const steps = list.map((q) => { const r = toDrive(q, at); start ??= r.start; at = r.end; return r.step })
    autos.push({ id: uid(), name: unique(k.slice(5)), start: start!, steps })
  }
  // Where the original stops between two paths, so does this one.
  const keepStops = (steps: Step[]) => steps.forEach((s, i) => { if (s.type === 'drive' && s.endSpeed <= 0 && steps[i + 1]?.type === 'drive') s.halt = true; childLists(s).forEach(keepStops) })
  autos.forEach((a) => keepStops(a.steps))
  if (!known) throw new Error('No PathPlanner, Choreo or BLine paths in there. Pick .path, .auto or .traj files, or BLine\'s path files.')
  if (!autos.length && !notes.size) throw new Error('Those files have no paths in them. For Choreo, pick the .traj files next to the .chor file.')
  if (act.added.length) notes.add(`New actions: ${act.added.map((a) => a.name).join(', ')}. Open Actions to say what each one runs and how long it takes.`)
  const { length: L, width: W } = p.field
  if (autos.some((a) => a.start.x > L / 2 && a.start.x < L)) notes.add('Some of these start on the red side. StealthyPlot plans on blue and flips for red by itself.')
  if (autos.some((a) => a.start.x < 0 || a.start.y < 0 || a.start.x > L || a.start.y > W)) notes.add('Some of these start off this field. They may be for another year\'s game: check Field.')
  return { autos, actions: act.added, robot, notes: [...notes] }
}
