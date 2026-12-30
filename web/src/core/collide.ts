import type { Field, FieldShape, Pose, Robot } from './types.ts'

/** How deep the robot's bumpers are into a wall shape (0 = clear). Separating-axis test. */
export function depthInto(p: Pose, robot: Pick<Robot, 'length' | 'width'>, z: FieldShape, pad = 0): number {
  const hl = robot.length / 2 + pad, hw = robot.width / 2 + pad
  const c = Math.cos(p.h), s = Math.sin(p.h)
  const dx = z.x - p.x, dy = z.y - p.y
  const ex = z.w / 2, ey = z.h / 2
  const ac = Math.abs(c), as = Math.abs(s)
  const d1 = ex + hl * ac + hw * as - Math.abs(dx)
  if (d1 <= 0) return 0
  const d2 = ey + hl * as + hw * ac - Math.abs(dy)
  if (d2 <= 0) return 0
  const d3 = hl + ex * ac + ey * as - Math.abs(dx * c + dy * s)
  if (d3 <= 0) return 0
  const d4 = hw + ex * as + ey * ac - Math.abs(-dx * s + dy * c)
  if (d4 <= 0) return 0
  return Math.min(d1, d2, d3, d4)
}

/** Worst overlap with any wall or the field edge. */
export function hitDepth(p: Pose, robot: Robot, field: Field, pad = 0): number {
  const c = Math.abs(Math.cos(p.h)), s = Math.abs(Math.sin(p.h))
  const rx = robot.length / 2 * c + robot.width / 2 * s, ry = robot.length / 2 * s + robot.width / 2 * c
  // The field edge gets no padding: starting against the wall is normal.
  let d = Math.max(0, rx - p.x, p.x + rx - field.length, ry - p.y, p.y + ry - field.width)
  for (const z of field.shapes) if (z.kind === 'wall') d = Math.max(d, depthInto(p, robot, z, pad))
  return d
}
