import { hasRejoin, joinTargets, TOO_MANY } from './join.ts'
import { TOUCH } from './blend.ts'
import { hitDepth } from './collide.ts'
import { allSteps, childLists, cover, hasDrive, plainSteps, reachable, visibleTags, type Route } from './flow.ts'
import type { Auto, Check, Project, Step } from './types.ts'

export interface Problem {
  level: 'error' | 'warn'; text: string; stepId?: string
  fix?: 'faster' | 'around' | 'clearCurves'
  /** where to look: a moment, and the answers that lead there */
  time?: number; choices?: Map<string, boolean>
}

const reachableOnce = (p: Project, id: string) => allSteps(p.autos.find((a) => a.id === id)?.steps ?? []).flatMap((s) => (s.type === 'call' ? [s.block] : []))

export function findProblems(p: Project, auto: Auto, routes: Route[]): Problem[] {
  const out: Problem[] = [], once = new Set<string>()
  const add = (x: Problem) => { const k = x.text + x.stepId; if (!once.has(k)) { once.add(k); out.push(x) } }
  const steps = reachable(p, auto)

  if (hitDepth(auto.start, p.robot, p.field) > 0.01) add({ level: 'error', text: 'The robot starts inside a wall or off the field.' })
  // Drives that no previewed route reaches still get checked for walls.
  const shown = new Set(routes.flatMap((r) => r.run.spans.map((s) => s.stepId)))
  for (const s of [...routes.flatMap((r) => r.run.spans), ...cover(p, auto).spans.filter((q) => !shown.has(q.stepId))]) if (s.tr) {
    let worst = 0
    for (let i = 0; i < s.tr.n; i += 2) worst = Math.max(worst, hitDepth({ x: s.tr.x[i], y: s.tr.y[i], h: s.tr.h[i] }, p.robot, p.field))
    if (worst > TOUCH) add({ level: 'error', stepId: s.stepId, text: `"${s.label}" hits a wall (${Math.round(worst * 100)} cm).${s.drive?.joins ? ' Move the rejoin spot, or add a drive before it.' : ''}`, fix: s.drive?.joins ? undefined : 'around' })
  }
  const slowest = routes.reduce((a, b) => (b.run.time > a.run.time ? b : a), routes[0])
  if (slowest && slowest.run.time > p.autoSeconds) add({ level: 'warn', text: `The longest route takes ${slowest.run.time.toFixed(1)} s but auto is ${p.autoSeconds} s.`, fix: 'faster' })

  const check = (c: Check | null, stepId: string) => {
    if (c?.kind === 'condition' && !p.conditions.some((q) => q.id === c.id)) add({ level: 'error', stepId, text: 'This decision has no condition picked.' })
  }
  for (const s of steps) {
    if (s.type === 'drive') {
      if (!s.points.length) add({ level: 'warn', stepId: s.id, text: `"${s.name}" has no points. Click the map to add one.` })
      for (const e of s.events) if (!p.actions.some((a) => a.id === e.action)) add({ level: 'error', stepId: s.id, text: `"${s.name}" runs an action that no longer exists.` })
    }
    if (s.type === 'action' && !p.actions.some((a) => a.id === s.action)) add({ level: 'error', stepId: s.id, text: 'This step has no action picked.' })
    if (s.type === 'if' || s.type === 'until' || s.type === 'repeat') check(s.check, s.id)
    if (s.type === 'call' && !p.autos.some((a) => a.id === s.block)) add({ level: 'error', stepId: s.id, text: 'This step has no block picked.' })
    if (s.type === 'together' && s.lanes.filter(hasDrive).length > 1) add({ level: 'error', stepId: s.id, text: 'Two lanes both drive at the same time. Only one can.' })
  }
  for (const a of [auto, ...p.autos.filter((q) => q.id !== auto.id && steps.some((s) => s.type === 'call' && s.block === q.id))]) if (hasRejoin(a.steps)) {
    const made = new Set(allSteps(plainSteps(p, a)).filter((s) => s.type === 'drive').map((s) => s.id))
    const look = (list: Step[]) => list.forEach((s, i) => {
      if (s.type === 'rejoin') {
        if (!joinTargets(a.steps, s.id).some((d) => d.id === s.drive)) add({ level: 'error', stepId: s.id, text: 'This rejoin has no path to join. Pick one.' })
        else if (!made.has(s.id)) add({ level: 'error', stepId: s.id, text: 'This rejoin, or the path it joins, can never be reached. Check the steps before it.' })
        if (i < list.length - 1) add({ level: 'warn', stepId: list[i + 1].id, text: 'Steps right after a rejoin never run. Move them before it.' })
      }
      childLists(s).forEach(look)
    })
    look(a.steps)
    if (allSteps(plainSteps(p, a)).length >= TOO_MANY) add({ level: 'error', text: 'Too many decisions with rejoins. Use fewer in one auto.' })
  }
  const calls = (id: string, trail: string[]): boolean => trail.includes(id) || reachableOnce(p, id).some((b) => calls(b, [...trail, id]))
  if (calls(auto.id, [])) add({ level: 'error', text: 'A block ends up running itself. Remove the loop.' })
  // A long stretch without tags means the position estimate drifts.
  if (p.robot.cameras.length) for (const r of routes) {
    let blind = 0, worst = 0, where: string | undefined
    for (const s of r.run.spans) if (s.tr && s.tr.n > 1) {
      const n = Math.max(1, Math.ceil(s.tr.time / 0.1))
      for (let i = 0; i < n; i++) {
        const j = Math.floor((i / n) * (s.tr.n - 1))
        blind = visibleTags(p, { x: s.tr.x[j], y: s.tr.y[j], h: s.tr.h[j] }).length ? 0 : blind + s.tr.time / n
        if (blind > worst) { worst = blind; where = s.stepId }
      }
    }
    if (worst > 2.5) add({ level: 'warn', stepId: where, text: `No AprilTag in view for ${worst.toFixed(1)} s of driving. Turn the robot or add a camera so it can correct its position.` })
  }
  return out
}
