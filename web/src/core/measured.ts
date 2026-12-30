// Turns what the robot's measuring tests found into the planner's own numbers.
import { limits } from './path.ts'
import type { Robot, Tuning } from './types.ts'

/** What every test reports: the wheel radius (mm) and top speed the robot was set to. Its speeds are off if that radius was. */
interface Base { when: number; radius: number; limit: number }
interface Top { top: number; reached: number; volts: number | null }
/** The last result of each test in robot/library/core/Measure.java. Any of them can be missing. */
export interface Measured {
  DELAY?: Base & { lag: number }
  /** real wheel size over the size in the code */
  WHEELS?: Base & { wheels: number }
  SPIN?: Base & Top & { spinUp: number }
  /** ask is how hard it was told to stop. gyro: the wheels were checked for slipping. A long run finds the top speed too */
  RUN?: Base & Partial<Top> & { accel: number; brake: number; ask: number; gyro: boolean }
}
export type TestId = keyof Measured

export function readMeasured(text: string): Measured {
  const need: Record<TestId, string[]> = { DELAY: ['lag'], WHEELS: ['wheels'], SPIN: ['spinUp', 'top', 'reached'], RUN: ['accel', 'brake', 'ask'] }, out: Record<string, unknown> = {}
  try { const m = JSON.parse(text); for (const [id, keys] of Object.entries(need)) if ([...keys, 'when', 'radius', 'limit'].every((k) => Number.isFinite(m?.[id]?.[k])) && m[id].radius > 10) out[id] = m[id] } catch { /* nothing measured */ }
  return out as Measured
}

export interface Finding { label: string; unit: string; dp: number; from: number; to: number }
export interface Adjusted { robot: Partial<Robot>; tuning: Partial<Tuning>; list: Finding[]; notes: string[] }

/** True once the planner already uses all of them. */
export const inUse = (a: Adjusted) => a.list.every((f) => Math.abs(f.to - f.from) < 0.6 * 10 ** -f.dp)

/** Only touches the numbers whose test was done. */
export function adjust(r: Robot, t: Tuning, m: Measured): Adjusted {
  const robot: Partial<Robot> = {}, tuning: Partial<Tuning> = {}, list: Finding[] = [], notes: string[] = []
  const put = (key: keyof Robot, label: string, unit: string, dp: number, to: number) => { const v = +to.toFixed(4); (robot as Record<string, number>)[key] = v; list.push({ label, unit, dp, from: r[key] as number, to: v }) }
  const { DELAY, WHEELS, SPIN, RUN } = m

  let radius = r.wheelRadius
  if (WHEELS) {
    const k = WHEELS.wheels
    if (k < 0.85 || k > 1.15) notes.push(`The wheels turned ${Math.round(Math.abs(1 / k - 1) * 100)}% ${k < 1 ? 'more' : 'less'} than the robot did. That is too much for worn wheels, so check the gear ratio and wheelbase in TunerConstants, then do that test again.`)
    else if (Math.abs(k - 1) > 0.003) {
      // Below this it is only noise.
      radius = (WHEELS.radius / 1000) * k
      put('wheelRadius', 'Wheel radius', 'm', 4, radius)
      notes.push(`Also set kWheelRadius in TunerConstants to ${(radius / 0.0254).toFixed(3)} inches, if you haven't yet. Until then the robot measures every distance ${(Math.abs(1 / k - 1) * 100).toFixed(1)}% too ${k < 1 ? 'long' : 'short'}.`)
    }
  }
  /** From what the wheels said to what the robot did. */
  const real = (b: Base) => (WHEELS ? radius / (b.radius / 1000) : 1)

  const fast = RUN?.top !== undefined && RUN.reached !== undefined ? RUN as Base & Top : SPIN
  if (fast) {
    // The robot code won't go past its own top speed. Reaching exactly that says nothing about the motors.
    if (fast.reached > 0.97 * fast.limit && fast.top < 1.03 * fast.limit) notes.push('It reached the top speed the code allows, so the real one may be higher. That number was left alone.')
    else put('topSpeed', 'Speed at 12 V', 'm/s', 2, fast.top * real(fast) * (fast.volts && fast.volts > 7 ? 12 / fast.volts : 1))
  }

  let accel: number | null = null
  if (RUN) {
    const scale = RUN.gyro ? 1 : real(RUN), carpet = r.grip * 9.81, motors = (4 * Math.min(r.maxTorque, r.stallTorque) * r.gearing) / radius / r.mass
    accel = RUN.accel * scale
    if (!RUN.gyro && accel > 1.01 * carpet) { accel = carpet; notes.push("The wheels sped up faster than the tire grip allows, so they probably slipped. The grip was left alone, because the gyro hadn't proven itself yet. Drive around hard for a bit, then do that test again.") }
    if (motors <= carpet || accel > motors) put('maxTorque', 'Torque at current limit', 'N·m', 2, Math.min(r.stallTorque, (accel * r.mass * radius) / (4 * r.gearing)))
    // Grip decides how late an auto brakes, so it never goes above what stopping has shown.
    const short = RUN.brake < 0.9 * RUN.ask, brake = RUN.brake * scale
    const grip = Math.min(motors > carpet ? accel : carpet, short ? brake : carpet)
    if (motors > carpet || short) put('grip', 'Tire grip', 'µ', 2, grip / 9.81)
    if (short) notes.push(`Told to stop at ${RUN.ask.toFixed(1)} m/s², it only managed ${RUN.brake.toFixed(1)}. That makes autos overshoot. The lower grip makes them brake sooner.`)
  }

  if (SPIN && accel !== null) {
    const moi = (r.mass * limits(r).lever * accel) / SPIN.spinUp
    if (moi > 0.3 && moi < 40) put('moi', 'Turning inertia', 'kg·m²', 1, moi)
  }
  if (DELAY) {
    tuning.lead = +Math.max(0, Math.min(0.2, DELAY.lag)).toFixed(3)
    list.push({ label: 'Look ahead', unit: 's', dp: 3, from: t.lead, to: tuning.lead })
  }
  return { robot, tuning, list, notes }
}
/** How far past the end a drive at full speed would slide, in meters, with the numbers the robot had. */
export function overshoot(m: NonNullable<Measured['RUN']>, r: Robot) { const v = m.limit * r.effort; return m.brake >= 0.9 * m.ask ? 0 : (v * v) / 2 * (1 / m.brake - 1 / m.ask) }
