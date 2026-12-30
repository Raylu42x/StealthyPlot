import type { Field, FieldShape, FieldTag, Project, Robot, Spot, Tuning } from './types.ts'
import { uid } from './types.ts'
import { optimizeAuto } from './optimize.ts'

// Tag positions: WPILib 2026-rebuilt-welded.json.
const L = 16.541, W = 8.069
const blueTags: [number, number, number, number, number][] = [
  [17, 4.663, 0.644, 0.889, 0], [18, 4.626, 3.431, 1.124, 270], [19, 5.229, 3.679, 1.124, 0], [20, 5.229, 4.035, 1.124, 0],
  [21, 4.626, 4.638, 1.124, 90], [22, 4.663, 7.425, 0.889, 0], [23, 4.588, 7.425, 0.889, 180], [24, 4.27, 4.638, 1.124, 90],
  [25, 4.022, 4.39, 1.124, 180], [26, 4.022, 4.035, 1.124, 180], [27, 4.27, 3.431, 1.124, 270], [28, 4.588, 0.644, 0.889, 180],
  [29, 0.008, 0.666, 0.552, 0], [30, 0.008, 1.098, 0.552, 0], [31, 0.008, 3.746, 0.552, 0], [32, 0.008, 4.178, 0.552, 0],
]
const rad = (d: number) => (d * Math.PI) / 180

// Hub, bump, trench divider come from the tag layout and agree with the 47 in
// hub, 73 in bump, 12 in divider. Tower and depot are approximate.
const blueShapes: Omit<FieldShape, 'id' | 'side'>[] = [
  { name: 'Hub', kind: 'wall', x: 4.626, y: 4.035, w: 1.194, h: 1.194 },
  { name: 'Bump', kind: 'slow', speed: 1.5, x: 4.626, y: 2.511, w: 1.128, h: 1.854 },
  { name: 'Bump', kind: 'slow', speed: 1.5, x: 4.626, y: 5.558, w: 1.128, h: 1.854 },
  { name: 'Trench wall', kind: 'wall', x: 4.626, y: 1.431, w: 1.128, h: 0.305 },
  { name: 'Trench wall', kind: 'wall', x: 4.626, y: 6.638, w: 1.128, h: 0.305 },
  { name: 'Tower', kind: 'wall', x: 0.535, y: 3.746, w: 1.07, h: 1.0 },
  { name: 'Depot', kind: 'mark', x: 0.343, y: 5.965, w: 0.686, h: 1.067 },
]

export function rebuiltField(): Field {
  const tags: FieldTag[] = []
  const redId: Record<number, number> = { 17: 1, 18: 2, 19: 3, 20: 4, 21: 5, 22: 6, 23: 7, 24: 8, 25: 9, 26: 10, 27: 11, 28: 12, 29: 13, 30: 14, 31: 15, 32: 16 }
  for (const [id, x, y, z, yaw] of blueTags) {
    tags.push({ id, x, y, z, yaw: rad(yaw) })
    tags.push({ id: redId[id], x: L - x, y: W - y, z, yaw: rad((yaw + 180) % 360) })
  }
  tags.sort((a, b) => a.id - b.id)
  const shapes: FieldShape[] = []
  for (const s of blueShapes) {
    shapes.push({ ...s, id: uid(), side: 'blue' })
    shapes.push({ ...s, id: uid(), side: 'red', x: L - s.x, y: W - s.y })
  }
  shapes.push({ id: uid(), name: 'Fuel', kind: 'mark', side: 'none', x: L / 2, y: W / 2, w: 1.83, h: 4.6 })
  return { name: '2026 REBUILT', length: L, width: W, symmetry: 'rotate', origin: 'corner', tags, shapes }
}

/** Reads the field JSON that ships with WPILib (2026 AprilTag layouts and 2027 field files). */
export function importWpilibField(text: string, keep: Field): Field {
  const d = JSON.parse(text)
  const dim = d['field-dimensions'] ?? d.field
  const list = d['field-tags'] ?? d.tags
  if (!dim?.length || !dim?.width || !Array.isArray(list)) throw new Error('This is not a WPILib field or AprilTag layout file.')
  const tags = list.map((t: any): FieldTag => {
    const p = t.pose.translation, q = t.pose.rotation.quaternion
    return { id: t.ID, x: p.x, y: p.y, z: p.z, yaw: Math.atan2(2 * (q.W * q.Z + q.X * q.Y), 1 - 2 * (q.Y * q.Y + q.Z * q.Z)) }
  })
  // Tags on both sides of zero mean the file measures from the middle of the field.
  const center = tags.some((t: FieldTag) => t.x < -0.5)
  if (center) for (const t of tags) { t.x += dim.length / 2; t.y += dim.width / 2 }
  const same = Math.abs(dim.length - keep.length) < 0.1 && Math.abs(dim.width - keep.width) < 0.1
  return { ...keep, name: d.name ?? (d.game ? `${d.season ?? ''} ${d.game}`.trim() : 'Imported field'), length: dim.length, width: dim.width, origin: center ? 'center' : 'corner', tags, shapes: same ? keep.shapes : [] }
}

/** Kraken X60 swerve; geometry and speed from the team's Tuner X constants. Mass and MoI need measuring. */
export function defaultRobot(): Robot {
  return {
    teamPackage: 'frc.robot', wpilibYear: 2026, ctre: true, mass: 60, moi: 6, length: 0.83, width: 0.83,
    wheelbase: 0.5207, trackwidth: 0.5207, wheelRadius: 0.0508, gearing: 6.746, topSpeed: 4.58,
    stallTorque: 7.09, maxTorque: 2.32, grip: 1.1, effort: 0.85,
    cameras: [{ id: uid(), name: 'limelight', kind: 'limelight', x: 0.3, y: 0, z: 0.5, yaw: 0, pitch: 0, fov: rad(80), range: 4.5 }],
  }
}
export const defaultTuning = (): Tuning => ({ kPosition: 5, kHeading: 6, lead: 0.06, tolPosition: 0.04, tolHeading: rad(2.5), tagRange: 5, tagJump: 1, stuckTime: 0.5, tagWait: 0.8 })

const D90 = Math.PI / 2
/** The sample, with its curves already optimized. */
export function sampleProject(): Project {
  const p = rawSample()
  return { ...p, autos: p.autos.map((a) => optimizeAuto(p, a, 150).auto) }
}
function rawSample(): Project {
  const spot = (name: string, x: number, y: number, h: number | null): Spot => ({ id: uid(), name, x, y, h })
  const shoot = spot('Shooting spot', 2.6, 2.3, Math.atan2(4.035 - 2.3, 4.626 - 2.6))
  const pt = (x: number, y: number, h: number | null, slack = 0.15) => ({ id: uid(), x, y, h, in: null, out: null, speed: null, slack, spot: null as string | null })
  const at = (s: Spot) => ({ ...pt(s.x, s.y, s.h, 0), spot: s.id })
  const drive = (name: string, points: ReturnType<typeof pt>[], extra = {}) => ({
    id: uid(), type: 'drive' as const, name, points, startOut: null, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [], reroute: true, patience: 1, ...extra,
  })
  const intake = { id: uid(), name: 'Intake', color: '#4cc38a', kind: 'function' as const, seconds: 1, fn: { call: 'functions.intake', returns: 'command' as const, params: [] }, args: [] }
  const shot = { id: uid(), name: 'Shoot', color: '#f5a524', kind: 'function' as const, seconds: 1.6, fn: { call: 'functions.shoot', returns: 'command' as const, params: [] }, args: [] }
  const spin = { id: uid(), name: 'Spin up shooter', color: '#b18cff', kind: 'function' as const, seconds: 0.6, fn: { call: 'functions.spinUp', returns: 'command' as const, params: [{ name: 'rps', type: 'number' as const, java: 'double' }] }, args: [60] }
  const back = drive('Back to shoot', [pt(5.8, 0.65, 0), pt(3.5, 0.65, 0), at(shoot)])
  const has = { id: uid(), name: 'Has fuel', kind: 'function' as const, fn: { call: 'functions.hasFuel', returns: 'boolean' as const, params: [] } }
  return {
    version: 1, name: 'My autos', autoSeconds: 20, field: rebuiltField(), robot: defaultRobot(), tuning: defaultTuning(),
    actions: [intake, shot, spin], conditions: [has], spots: [shoot],
    others: [], buffer: 1,
    autos: [{
      id: uid(), name: 'Right trench sweep', start: { x: 3.4, y: 0.65, h: 0 },
      steps: [
        drive('To shooting spot', [at(shoot)], { events: [{ id: uid(), action: spin.id, at: 0, to: null }] }),
        { id: uid(), type: 'action', action: shot.id, wait: true, timeout: 2.5 },
        drive('Collect fuel', [pt(3.5, 0.65, 0), pt(5.8, 0.65, 0), pt(7.7, 2.2, D90), pt(7.7, 4.4, D90, 0)], { events: [{ id: uid(), action: intake.id, at: 0.6, to: 1 }], zones: [{ id: uid(), from: 0.78, to: 1, maxSpeed: 2, maxAccel: null, maxSpin: null }] }),
        {
          id: uid(), type: 'if', check: { kind: 'condition', id: has.id }, sim: true,
          yes: [back, { id: uid(), type: 'action', action: shot.id, wait: true, timeout: 2.5 }],
          no: [drive('Try deeper', [pt(8.6, 5.6, 0, 0)], { events: [{ id: uid(), action: intake.id, at: 0, to: 1 }] }), { id: uid(), type: 'rejoin', drive: back.id, at: 0.35 }],
        },
      ],
    }],
  }
}

export function emptyAuto(name: string) {
  return { id: uid(), name, start: { x: 3.4, y: 2.3, h: 0 }, steps: [] }
}
