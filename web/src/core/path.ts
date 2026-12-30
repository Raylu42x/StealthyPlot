// Path + speed planner. robot/library/core/PathPlan.java is a line-for-line port: the
// robot re-plans each drive from its live pose, so both sides must agree.
// test/parity.test.ts writes the golden file that the Java test checks against.
import type { DriveStep, Field, FieldShape, PathPoint, Pose, Robot, XY } from './types.ts'

export interface StartState extends Pose { speed: number; dir: number }

export interface Trajectory {
  n: number; length: number; time: number
  x: Float64Array; y: Float64Array; h: Float64Array
  /** travel direction, distance, speed, seconds since start, turn rate */
  dir: Float64Array; s: Float64Array; v: Float64Array; t: Float64Array; w: Float64Array
  /** sample index of each path point */
  anchors: number[]
  /** true if this is a turn in place */
  spin: boolean
}

const EPS = 1e-9
export const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a))
const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v))

export interface Handles { out: XY; in: XY }

/** Bezier handles per segment, filling in automatic ones. */
export function resolveHandles(start: StartState, startOut: XY | null, pts: PathPoint[]): Handles[] {
  const P: XY[] = [start, ...pts]
  const dist = (a: XY, b: XY) => Math.hypot(b.x - a.x, b.y - a.y)
  const outs: (XY | null)[] = [startOut, ...pts.map((p) => p.out)]
  const ins: (XY | null)[] = [null, ...pts.map((p) => p.in)]
  const o = outs[0]
  if (P.length > 1 && start.speed > (o ? 0.3 : 0.05)) {
    // Arriving on the move: keep going the same way so the robot doesn't swerve.
    // A saved handle only gives its length, and only if it points about the same way.
    const d = o && Math.abs(wrap(Math.atan2(o.y, o.x) - start.dir)) <= 0.35 ? Math.hypot(o.x, o.y) : dist(P[0], P[1]) * 0.4
    outs[0] = { x: Math.cos(start.dir) * d, y: Math.sin(start.dir) * d }
  }
  for (let i = 1; i < P.length - 1; i++) {
    if (outs[i] && ins[i]) continue
    const a = dist(P[i - 1], P[i]), b = dist(P[i], P[i + 1])
    let dx: number, dy: number
    const given = outs[i] ?? (ins[i] ? { x: -ins[i]!.x, y: -ins[i]!.y } : null)
    if (given) { dx = given.x; dy = given.y } else {
      // Non-uniform Catmull-Rom tangent: smooth without overshooting short legs.
      const wa = b / Math.max(a, EPS), wb = a / Math.max(b, EPS)
      dx = (P[i].x - P[i - 1].x) * wa + (P[i + 1].x - P[i].x) * wb
      dy = (P[i].y - P[i - 1].y) * wa + (P[i + 1].y - P[i].y) * wb
    }
    const m = Math.hypot(dx, dy)
    if (m < EPS) { dx = 1; dy = 0 } else { dx /= m; dy /= m }
    if (!outs[i]) outs[i] = { x: dx * b * 0.38, y: dy * b * 0.38 }
    if (!ins[i]) ins[i] = { x: -dx * a * 0.38, y: -dy * a * 0.38 }
  }
  const last = P.length - 1
  if (last > 0) {
    if (!ins[last]) {
      const from = outs[last - 1] ? { x: P[last - 1].x + outs[last - 1]!.x, y: P[last - 1].y + outs[last - 1]!.y } : P[last - 1]
      ins[last] = { x: (from.x - P[last].x) * 0.38, y: (from.y - P[last].y) * 0.38 }
    }
    if (!outs[0]) {
      const to = { x: P[1].x + ins[1]!.x, y: P[1].y + ins[1]!.y }
      outs[0] = { x: (to.x - P[0].x) * 0.38, y: (to.y - P[0].y) * 0.38 }
    }
  }
  const r: Handles[] = []
  for (let i = 0; i < last; i++) r.push({ out: outs[i]!, in: ins[i + 1]! })
  return r
}

export function samplesFor(chord: number): number {
  return clamp(Math.ceil(chord / 0.04), 12, 160)
}

export function limits(r: Robot) {
  const lever = Math.hypot(r.wheelbase, r.trackwidth) / 2
  return {
    accel: r.grip * 9.81 * r.effort,
    top: r.topSpeed * r.effort,
    lever,
    /** linear acceleration used up per rad/s² of spin-up */
    spinCost: r.moi / (r.mass * lever),
  }
}

/** Forward acceleration the motors can give at a wheel speed (m/s²). */
export function motorAccel(r: Robot, wheelSpeed: number): number {
  const torque = Math.min(r.maxTorque, r.stallTorque * Math.max(0, 1 - wheelSpeed / r.topSpeed))
  return (4 * torque * r.gearing) / r.wheelRadius / r.mass * r.effort
}

/** Shape-preserving cubic through (xs, ys); flat at both ends. */
export function pchip(xs: number[], ys: number[], x: number): number {
  const n = xs.length
  if (n === 1 || x <= xs[0]) return ys[0]
  if (x >= xs[n - 1]) return ys[n - 1]
  let i = 0
  while (i < n - 2 && x > xs[i + 1]) i++
  const slope = (k: number) => (ys[k + 1] - ys[k]) / Math.max(xs[k + 1] - xs[k], EPS)
  const tangent = (k: number) => {
    if (k === 0 || k === n - 1) return 0
    const a = slope(k - 1), b = slope(k)
    return a * b <= 0 ? 0 : (2 * a * b) / (a + b)
  }
  const h = xs[i + 1] - xs[i], u = (x - xs[i]) / h, u2 = u * u, u3 = u2 * u
  return (2 * u3 - 3 * u2 + 1) * ys[i] + (u3 - 2 * u2 + u) * h * tangent(i)
    + (-2 * u3 + 3 * u2) * ys[i + 1] + (u3 - u2) * h * tangent(i + 1)
}

export function planDrive(start: StartState, drive: DriveStep, robot: Robot, field: Field): Trajectory {
  const slow = field.shapes.filter((s) => s.kind === 'slow')
  const pts = drive.points
  const P: XY[] = [start, ...pts]
  let chord = 0
  for (let i = 1; i < P.length; i++) chord += Math.hypot(P[i].x - P[i - 1].x, P[i].y - P[i - 1].y)
  if (pts.length === 0 || chord < 0.02) return planSpin(start, drive, robot)

  const handles = resolveHandles(start, drive.startOut, pts)
  const counts = handles.map((_, i) => samplesFor(Math.hypot(P[i + 1].x - P[i].x, P[i + 1].y - P[i].y)))
  const n = counts.reduce((a, b) => a + b, 0) + 1
  const x = new Float64Array(n), y = new Float64Array(n), h = new Float64Array(n), dir = new Float64Array(n)
  const s = new Float64Array(n), k = new Float64Array(n), v = new Float64Array(n), t = new Float64Array(n), w = new Float64Array(n)
  const anchors = [0]
  let idx = 0
  for (let seg = 0; seg < handles.length; seg++) {
    const a = P[seg], d = P[seg + 1]
    const bx = a.x + handles[seg].out.x, by = a.y + handles[seg].out.y
    const cx = d.x + handles[seg].in.x, cy = d.y + handles[seg].in.y
    const m = counts[seg]
    for (let j = seg === 0 ? 0 : 1; j <= m; j++) {
      const u = j / m, q = 1 - u
      x[idx] = q * q * q * a.x + 3 * q * q * u * bx + 3 * q * u * u * cx + u * u * u * d.x
      y[idx] = q * q * q * a.y + 3 * q * q * u * by + 3 * q * u * u * cy + u * u * u * d.y
      const dx = 3 * (q * q * (bx - a.x) + 2 * q * u * (cx - bx) + u * u * (d.x - cx))
      const dy = 3 * (q * q * (by - a.y) + 2 * q * u * (cy - by) + u * u * (d.y - cy))
      const ex = 6 * (q * (cx - 2 * bx + a.x) + u * (d.x - 2 * cx + bx))
      const ey = 6 * (q * (cy - 2 * by + a.y) + u * (d.y - 2 * cy + by))
      const sp = Math.hypot(dx, dy)
      if (sp > 1e-6) {
        dir[idx] = Math.atan2(dy, dx)
        k[idx] = Math.abs(dx * ey - dy * ex) / (sp * sp * sp)
      } else {
        dir[idx] = idx > 0 ? dir[idx - 1] : Math.atan2(d.y - a.y, d.x - a.x)
        k[idx] = 0
      }
      if (idx > 0) s[idx] = s[idx - 1] + Math.hypot(x[idx] - x[idx - 1], y[idx] - y[idx - 1])
      idx++
    }
    anchors.push(idx - 1)
  }
  const L = s[n - 1]

  // Heading along the path
  if (drive.aim) {
    const face = (i: number) => Math.atan2(drive.aim!.y - y[i], drive.aim!.x - x[i]) + drive.aim!.offset
    const blend = Math.min(1.2, L / 2)
    const off = wrap(start.h - face(0))
    let prev = face(0)
    for (let i = 0; i < n; i++) {
      prev += wrap(face(i) - prev)
      const u = clamp(s[i] / blend, 0, 1)
      h[i] = prev + off * (1 - u * u * (3 - 2 * u))
    }
  } else {
    const ks = [0], kh = [start.h]
    pts.forEach((p, i) => {
      const at = s[anchors[i + 1]]
      if (p.h !== null && at > ks[ks.length - 1] + 1e-6) { ks.push(at); kh.push(kh[kh.length - 1] + wrap(p.h - kh[kh.length - 1])) }
    })
    for (let i = 0; i < n; i++) h[i] = pchip(ks, kh, s[i])
  }
  const h1 = new Float64Array(n), h2 = new Float64Array(n)
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1)
    h1[i] = (h[b] - h[a]) / Math.max(s[b] - s[a], EPS)
  }
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1)
    h2[i] = Math.abs((h1[b] - h1[a]) / Math.max(s[b] - s[a], EPS))
  }
  for (let i = 0; i < n; i++) h1[i] = Math.abs(h1[i])

  // Highest speed allowed at each sample
  const lim = limits(robot)
  const cap = drive.maxSpeed ?? Infinity
  const accel = new Float64Array(n).fill(Math.min(lim.accel, drive.maxAccel ?? Infinity))
  for (let i = 0; i < n; i++) {
    let vm = Math.min(cap, lim.top / (1 + lim.lever * h1[i]))
    const f = s[i] / L
    for (const z of drive.zones) if (f >= z.from && f <= z.to) {
      if (z.maxAccel !== null) accel[i] = Math.min(accel[i], Math.max(z.maxAccel, 0.1))
      if (z.maxSpeed !== null) vm = Math.min(vm, Math.max(z.maxSpeed, 0.05))
      if (z.maxSpin !== null) vm = Math.min(vm, Math.max(z.maxSpin, 0.05) / Math.max(h1[i], EPS))
    }
    vm = Math.min(vm, Math.sqrt(accel[i] / Math.max(k[i] + lim.spinCost * h2[i], EPS)))
    for (const z of slow) if (insideShape(z, x[i], y[i], robot)) vm = Math.min(vm, z.speed ?? 1.5)
    v[i] = vm
  }
  pts.forEach((p, i) => { if (p.speed !== null) v[anchors[i + 1]] = Math.min(v[anchors[i + 1]], Math.max(p.speed, 0.05)) })
  v[0] = Math.min(v[0], Math.max(0, start.speed))
  v[n - 1] = Math.min(v[n - 1], Math.max(0, drive.endSpeed))

  // Grip left for speeding up or braking after cornering and turning take their share
  const grip = (i: number, vv: number) => {
    const B = accel[i] - lim.spinCost * h2[i] * vv * vv
    const c = vv * vv * k[i]
    if (B <= c) return 0
    const q = lim.spinCost * h1[i]
    return (B * B - c * c) / (B * q + Math.sqrt(B * B - c * c + q * q * c * c))
  }
  for (let i = 0; i < n - 1; i++) {
    const m = motorAccel(robot, v[i] * (1 + lim.lever * h1[i])) / (1 + lim.spinCost * h1[i])
    const a = Math.min(grip(i, v[i]), m)
    v[i + 1] = Math.min(v[i + 1], Math.sqrt(v[i] * v[i] + 2 * a * (s[i + 1] - s[i])))
  }
  const brake = motorAccel(robot, 0)
  for (let i = n - 1; i > 0; i--) {
    const a = Math.min(grip(i, v[i]), brake / (1 + lim.spinCost * h1[i]))
    v[i - 1] = Math.min(v[i - 1], Math.sqrt(v[i] * v[i] + 2 * a * (s[i] - s[i - 1])))
  }
  for (let i = 1; i < n; i++) t[i] = t[i - 1] + (2 * (s[i] - s[i - 1])) / Math.max(v[i] + v[i - 1], 0.02)
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1)
    w[i] = (h[b] - h[a]) / Math.max(t[b] - t[a], EPS)
  }
  w[0] = 0
  if (drive.endSpeed <= 0) w[n - 1] = 0
  return { n, length: L, time: t[n - 1], x, y, h, dir, s, v, t, w, anchors, spin: false }
}

function planSpin(start: StartState, drive: DriveStep, robot: Robot): Trajectory {
  const last = drive.points[drive.points.length - 1]
  const goal = drive.aim ? Math.atan2(drive.aim.y - start.y, drive.aim.x - start.x) + drive.aim.offset : last?.h ?? start.h
  const d = wrap(goal - start.h), D = Math.abs(d)
  const lim = limits(robot)
  const a = Math.min(lim.accel, motorAccel(robot, 0)) / lim.spinCost, wm = lim.top / lim.lever
  const ta = Math.min(wm / a, Math.sqrt(D / a)), peak = a * ta
  const T = D < 1e-4 ? 0 : ta + D / Math.max(peak, EPS)
  const n = 41
  const f = () => new Float64Array(n)
  const r: Trajectory = { n, length: 0, time: T, x: f().fill(start.x), y: f().fill(start.y), h: f(), dir: f().fill(start.dir), s: f(), v: f(), t: f(), w: f(), anchors: [0, ...drive.points.map(() => n - 1)], spin: true }
  for (let i = 0; i < n; i++) {
    const t = (T * i) / (n - 1)
    let p: number, w: number
    if (t < ta) { p = a * t * t / 2; w = a * t } else if (t < T - ta) { p = a * ta * ta / 2 + peak * (t - ta); w = peak } else { const q = T - t; p = D - a * q * q / 2; w = a * q }
    r.t[i] = t; r.h[i] = start.h + Math.sign(d) * p; r.w[i] = Math.sign(d) * w
  }
  return r
}

/** Is any part of the robot (treated as a circle) over this shape? */
export function insideShape(z: FieldShape, x: number, y: number, robot: Robot): boolean {
  const r = Math.min(robot.length, robot.width) / 2
  return Math.abs(x - z.x) < z.w / 2 + r && Math.abs(y - z.y) < z.h / 2 + r
}

export interface Sample extends Pose { v: number; dir: number; w: number; s: number }
export function sampleAt(tr: Trajectory, time: number): Sample {
  let lo = 0, hi = tr.n - 1
  if (time <= 0) hi = 0
  else if (time >= tr.time) lo = hi
  else while (hi - lo > 1) { const m = (lo + hi) >> 1; if (tr.t[m] <= time) lo = m; else hi = m }
  const span = tr.t[hi] - tr.t[lo], u = span > EPS ? (time - tr.t[lo]) / span : 0
  const L = (a: Float64Array) => a[lo] + (a[hi] - a[lo]) * u
  return { x: L(tr.x), y: L(tr.y), h: L(tr.h), v: L(tr.v), w: L(tr.w), s: L(tr.s), dir: tr.dir[lo] + wrap(tr.dir[hi] - tr.dir[lo]) * u }
}
/** Seconds into the path at which a share (0..1) of the distance is done. */
export function timeAtFraction(tr: Trajectory, f: number): number {
  if (tr.spin) return tr.time * f
  const target = f * tr.length
  for (let i = 1; i < tr.n; i++) if (tr.s[i] >= target) {
    const u = (target - tr.s[i - 1]) / Math.max(tr.s[i] - tr.s[i - 1], EPS)
    return tr.t[i - 1] + (tr.t[i] - tr.t[i - 1]) * u
  }
  return tr.time
}
