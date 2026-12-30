import { useSyncExternalStore } from 'react'
import { emptyAuto, sampleProject } from './core/field.ts'
import { findConflicts, ghostOf, trackOf, type Conflict, type Ghost } from './core/conflicts.ts'
import { allRoutes, allSteps, childLists, linksOf, simulate, type Route, type Run } from './core/flow.ts'
import { hitDepth } from './core/collide.ts'
import { importPaths, looksImportable, type Imported, type SourceFile } from './core/importers.ts'
import { routeAround } from './core/optimize.ts'
import { joinTargets } from './core/join.ts'
import type { StartState, Trajectory } from './core/path.ts'
import type { Link } from './link.ts'
import type { Replay } from './core/replay.ts'
import { uid, type Auto, type Camera, type Check, type DriveStep, type OtherRobot, type PathPoint, type Project, type RejoinStep, type Step, type StepType, type XY } from './core/types.ts'

export type Tool = 'select' | 'drive' | 'action' | 'wall'
export type Dialog = null | 'robot' | 'field' | 'actions' | 'export' | 'help' | 'tuning' | 'import' | 'import-other'
export interface Pick { kind: 'point' | 'rect'; label: string; done: (a: XY, b: XY) => void; /** picking where this rejoin step joins */ join?: string; /** stays on until Done */ more?: boolean }
export interface Slot { parent: string | null; lane: number; index: number }
export interface UI {
  autoId: string; step: string | null; point: string | null; shape: string | null
  tool: Tool; dialog: Dialog; pick: Pick | null
  time: number; playing: boolean
  guesses: Map<string, boolean>
  show: { tags: boolean; cameras: boolean; routes: boolean; speed: boolean }
  note: string | null
  /** the other-robots panel */
  robots: boolean
  /** the my-robot panel. Only one of the two is open */
  live: boolean
  link: Link | null
  /** a recorded auto drawn over the plan */
  replay: Replay | null
}
interface State { project: Project; ui: UI; undo: Project[]; redo: Project[] }

const KEY = 'stealthyplot.project'
/** Fills in anything a file from an older version is missing. */
export function readProject(text: string): Project {
  const d = JSON.parse(text)
  if (d?.version !== 1 || !Array.isArray(d.autos) || !d.field || !d.robot) throw new Error('This is not a StealthyPlot project file.')
  const s = sampleProject()
  return { ...d, field: { ...d.field, origin: d.field.origin ?? 'corner' }, robot: { ...s.robot, ...d.robot, cameras: (d.robot.cameras ?? []).map((c: Partial<Camera>) => ({ kind: 'limelight', z: 0.5, pitch: 0, ...c })) }, tuning: { ...s.tuning, ...d.tuning }, spots: d.spots ?? [], others: d.others ?? [], buffer: d.buffer ?? 1, autos: (d.autos.some((a: Auto) => !a.block) ? d.autos : [emptyAuto('New auto'), ...d.autos]).map(({ run: _r, ...a }: Auto & { run?: unknown }) => a) }
}
function load(): Project {
  try { const t = localStorage.getItem(KEY); if (t) return readProject(t) } catch { /* fall through to the sample */ }
  return sampleProject()
}

const first = load()
let state: State = {
  project: first, undo: [], redo: [],
  ui: { autoId: first.autos[0].id, step: null, point: null, shape: null, tool: 'select', dialog: null, pick: null, time: 0, playing: false, guesses: new Map(), show: { tags: true, cameras: true, routes: true, speed: true }, note: null, robots: false, live: false, link: null, replay: null },
}
const subs = new Set<() => void>()
let saveTimer = 0
const emit = () => subs.forEach((f) => f())
export const getState = () => state
export const useApp = <T,>(pick: (s: State) => T): T => useSyncExternalStore((f) => { subs.add(f); return () => subs.delete(f) }, () => pick(state))

const persist = () => {
  clearTimeout(saveTimer)
  saveTimer = window.setTimeout(() => {
    try { localStorage.setItem(KEY, JSON.stringify(state.project)) } catch {
      try { localStorage.setItem(KEY, JSON.stringify({ ...state.project, field: { ...state.project.field, image: null } })); setUI({ note: 'The field picture is too big to autosave. Use Save file to keep it.' }) } catch { setUI({ note: 'Autosave failed. Use Save file to keep your work.' }) }
    }
  }, 250)
}

export function setUI(u: Partial<UI>) { state = { ...state, ui: { ...state.ui, ...u } }; emit() }
export const say = (note: string) => setUI({ note })

let group = ''
/** Change the project. Edits sharing a group key become one undo step until endGroup(). */
export function edit(fn: (p: Project) => void, key = '') {
  const next = structuredClone(state.project)
  fn(next)
  const merge = key !== '' && key === group
  group = key
  state = { ...state, project: next, undo: merge ? state.undo : [...state.undo.slice(-99), state.project], redo: [] }
  persist(); emit()
}
export const endGroup = () => { group = '' }
export function replaceProject(p: Project) {
  state = { ...state, project: p, undo: [...state.undo, state.project], redo: [], ui: { ...state.ui, autoId: p.autos[0].id, step: null, point: null, shape: null, guesses: new Map(), time: 0 } }
  persist(); emit()
}
function travel(from: 'undo' | 'redo', to: 'undo' | 'redo') {
  const list = state[from]; if (!list.length) return
  const p = list[list.length - 1]
  group = ''
  const autoId = p.autos.some((a) => a.id === state.ui.autoId) ? state.ui.autoId : p.autos[0].id
  state = { ...state, project: p, [from]: list.slice(0, -1), [to]: [...state[to], state.project], ui: { ...state.ui, autoId } }
  persist(); emit()
}
export const undo = () => travel('undo', 'redo')
export const redo = () => travel('redo', 'undo')

// ---- derived ----
export const currentAuto = (s: State = state): Auto => s.project.autos.find((a) => a.id === s.ui.autoId) ?? s.project.autos[0]
export const autoIn = (p: Project): Auto => p.autos.find((a) => a.id === state.ui.autoId) ?? p.autos[0]
export const stepIn = (p: Project, id: string) => allSteps(autoIn(p).steps).find((s) => s.id === id)
export function editStep<T extends Step>(id: string, fn: (s: T, p: Project) => void, key = '') {
  edit((p) => { const s = stepIn(p, id); if (s) fn(s as T, p) }, key)
}

let memo: { p?: Project; id?: string; g?: Map<string, boolean>; run?: Run; rp?: Project; rid?: string; routes?: Route[] } = {}
export function getRun(s: State = state): Run {
  if (memo.p !== s.project || memo.id !== s.ui.autoId || memo.g !== s.ui.guesses) memo = { ...memo, p: s.project, id: s.ui.autoId, g: s.ui.guesses, run: simulate(s.project, currentAuto(s), s.ui.guesses) }
  return memo.run!
}
export function getRoutes(s: State = state): Route[] {
  if (memo.rp !== s.project || memo.rid !== s.ui.autoId) memo = { ...memo, rp: s.project, rid: s.ui.autoId, routes: allRoutes(s.project, currentAuto(s)) }
  return memo.routes!
}
/** Our own robot, already on the map as the auto being edited. On the red side it is somebody else. */
export const isMe = (o: OtherRobot, autoId: string) => !o.from && !o.red && o.auto === autoId
let gmemo: { p?: Project; id?: string; ghosts?: Ghost[] } = {}
/** The other robots to draw. The auto being edited is not drawn over itself. */
export function getGhosts(s: State = state): Ghost[] {
  if (gmemo.p !== s.project || gmemo.id !== s.ui.autoId) gmemo = { p: s.project, id: s.ui.autoId, ghosts: s.project.others.filter((o) => o.show && !isMe(o, s.ui.autoId)).flatMap((o) => ghostOf(s.project, o) ?? []) }
  return gmemo.ghosts!
}
/** a or b is null when it is the robot being edited. */
export interface Meeting extends Conflict { first: Ghost | null; second: Ghost }
let cmemo: { ghosts?: Ghost[]; run?: Run; list?: Meeting[] } = {}
/** Conflicts on the route being shown, soonest first. */
export function getMeetings(s: State = state): Meeting[] {
  const ghosts = getGhosts(s), run = getRun(s)
  if (cmemo.ghosts !== ghosts || cmemo.run !== run) {
    const p = s.project, on = ghosts.filter((g) => g.o.check), list: Meeting[] = []
    const me = on.length ? trackOf(run, currentAuto(s).start, p.robot, p.autoSeconds) : null
    on.forEach((g, i) => {
      for (const c of findConflicts(me!, g.track, p.buffer)) list.push({ ...c, first: null, second: g })
      for (const h of on.slice(0, i)) for (const c of findConflicts(h.track, g.track, p.buffer)) list.push({ ...c, first: h, second: g })
    })
    cmemo = { ghosts, run, list: list.sort((a, b) => a.t - b.t) }
  }
  return cmemo.list!
}
/** When the last robot on the map finishes. */
export const getEnd = (s: State = state) => Math.max(getRun(s).time, s.ui.replay?.time ?? 0, ...getGhosts(s).map((g) => g.end))

/** Where the robot is when a step begins, on whichever route reaches it. */
export function startOf(stepId: string): StartState | undefined {
  return getRun().starts.get(stepId) ?? getRoutes().map((r) => r.run.starts.get(stepId)).find(Boolean)
}

/** A drive's planned path, on whichever route runs it from its beginning. */
/** The drive that runs into the next one after this, if it does. */
export const linkOf = (stepId: string) => linksOf(state.project, currentAuto()).get(stepId)
export function pathOf(stepId: string): Trajectory | undefined {
  const f = (r: Run) => r.spans.find((q) => q.stepId === stepId && q.tr)?.tr
  return f(getRun()) ?? getRoutes().map((r) => f(r.run)).find(Boolean)
}
export function nearestFraction(tr: Trajectory, w: XY): { at: number; d: number } {
  let b = 0, bd = Infinity
  for (let i = 0; i < tr.n; i++) { const d = Math.hypot(tr.x[i] - w.x, tr.y[i] - w.y); if (d < bd) { bd = d; b = i } }
  return { at: tr.length ? tr.s[b] / tr.length : 0, d: bd }
}
/** Drives a rejoin placed here could merge into. */
export function targetsAt(slot: Slot): DriveStep[] {
  const a = structuredClone(currentAuto())
  listAt(a, slot)?.splice(slot.index, 0, { id: '?', type: 'rejoin', drive: '', at: 0 })
  return joinTargets(a.steps, '?')
}
/** The closest spot on any path this rejoin may join. */
export const nearestJoin = (id: string, w: XY) => joinTargets(currentAuto().steps, id).flatMap((d) => { const tr = pathOf(d.id); return tr ? [{ id: d.id, tr, ...nearestFraction(tr, w) }] : [] }).sort((x, y) => x.d - y.d)[0]
/** Ask for the rejoin spot by clicking a path. */
export function pickRejoin(id: string) {
  setUI({ step: id, point: null, shape: null, pick: { kind: 'point', join: id, label: 'Click a yellow path at the spot where it should rejoin', done: (w) => {
    const near = nearestJoin(id, w)
    if (near) editStep<RejoinStep>(id, (q) => { q.drive = near.id; q.at = Math.round(near.at * 100) / 100 })
  } } })
}

// ---- steps ----
export function listAt(auto: Auto, slot: Slot): Step[] | undefined {
  if (!slot.parent) return auto.steps
  const s = allSteps(auto.steps).find((q) => q.id === slot.parent)
  return s && childLists(s)[slot.lane]
}
export function findSlot(auto: Auto, id: string): Slot | null {
  const look = (list: Step[], parent: string | null, lane: number): Slot | null => {
    for (let i = 0; i < list.length; i++) {
      if (list[i].id === id) return { parent, lane, index: i }
      const kids = childLists(list[i])
      for (let l = 0; l < kids.length; l++) { const r = look(kids[l], list[i].id, l); if (r) return r }
    }
    return null
  }
  return look(auto.steps, null, 0)
}
/** New steps go after the selected one, or at the end. */
export function nextSlot(): Slot {
  const a = currentAuto(), s = state.ui.step ? findSlot(a, state.ui.step) : null
  const rejoin = s && listAt(a, s)![s.index].type === 'rejoin' // nothing runs after one
  return s ? { ...s, index: s.index + (rejoin ? 0 : 1) } : { parent: null, lane: 0, index: a.steps.length }
}

export const newPoint = (at: XY, h: number | null = null, slack = 0.15): PathPoint => ({ id: uid(), x: at.x, y: at.y, h, in: null, out: null, speed: null, slack, spot: null })
export function makeStep(type: StepType, p: Project): Step {
  const id = uid()
  const check: Check = p.conditions[0] ? { kind: 'condition', id: p.conditions[0].id } : { kind: 'canFinish', spare: 0.5 }
  switch (type) {
    case 'drive': return { id, type, name: 'Drive', points: [], startOut: null, endSpeed: 0, maxSpeed: null, maxAccel: null, aim: null, events: [], zones: [], reroute: true, patience: 1 }
    case 'action': return { id, type, action: p.actions[0]?.id ?? '', wait: true, timeout: null }
    case 'wait': return { id, type, seconds: 0.5 }
    case 'until': return { id, type, check, timeout: 2, simSeconds: 0.5 }
    case 'if': return { id, type, check, yes: [], no: [], sim: true }
    case 'repeat': return { id, type, times: 2, check: null, sim: true, steps: [] }
    case 'together': return { id, type, lanes: [[], []], until: 'all' }
    case 'call': return { id, type, block: p.autos.find((a) => a.block && a.id !== state.ui.autoId)?.id ?? '' }
    case 'rejoin': return { id, type, drive: '', at: 0.5 }
    case 'stop': return { id, type }
  }
}
export function insertStep(step: Step, slot: Slot) {
  edit((p) => { listAt(autoIn(p), slot)?.splice(slot.index, 0, step) })
  setUI({ step: step.id, point: null, shape: null })
}
export function deleteStep(id: string) {
  const slot = findSlot(currentAuto(), id); if (!slot) return
  edit((p) => { listAt(autoIn(p), slot)!.splice(slot.index, 1) })
  const rest = listAt(currentAuto(), slot)
  setUI({ step: rest?.[Math.max(0, slot.index - 1)]?.id ?? slot.parent, point: null })
}
export function moveStep(id: string, to: Slot) {
  const a = currentAuto(), from = findSlot(a, id), step = allSteps(a.steps).find((s) => s.id === id)
  if (!from || !step) return
  if (to.parent && allSteps([step]).some((s) => s.id === to.parent)) return // not into itself
  edit((p) => {
    const auto = autoIn(p), target = listAt(auto, to), src = listAt(auto, from)
    if (!target || !src) return
    const [s] = src.splice(from.index, 1)
    target.splice(src === target && from.index < to.index ? to.index - 1 : to.index, 0, s)
  })
}
const fresh = (list: Step[]): Step[] => {
  const c = structuredClone(list), ids = new Map(allSteps(c).map((s) => [s.id, uid()]))
  for (const q of allSteps(c)) { q.id = ids.get(q.id)!; if (q.type === 'rejoin') q.drive = ids.get(q.drive) ?? q.drive; if (q.type === 'drive') { q.points.forEach((x) => (x.id = uid())); q.events.forEach((x) => (x.id = uid())); q.zones.forEach((x) => (x.id = uid())) } }
  return c
}
export function duplicateStep(id: string) {
  const a = currentAuto(), slot = findSlot(a, id), s = allSteps(a.steps).find((q) => q.id === id)
  if (slot && s) insertStep(fresh([s])[0], { ...slot, index: slot.index + 1 })
}

/** Click on the map: drive there, going around walls if needed. */
export function driveTo(at: XY, h: number | null = null, spot: string | null = null) {
  const slot = nextSlot(), p = state.project
  const step = makeStep('drive', p) as DriveStep
  const n = allSteps(currentAuto().steps).filter((s) => s.type === 'drive').length
  step.name = spot ? `To ${p.spots.find((s) => s.id === spot)?.name}` : `Drive ${n + 1}`
  const last = { ...newPoint(at, h, 0), spot }
  // Insert it empty to learn where the robot is at that moment.
  insertStep(step, slot)
  const from = startOf(step.id)
  const via = from ? routeAround(from, at, p.robot, p.field) ?? [] : []
  edit((q) => { (stepIn(q, step.id) as DriveStep).points = [...via.map((v) => newPoint(v)), last] })
  // Two edits, one undo.
  state = { ...state, undo: state.undo.slice(0, -1) }
  setUI({ step: step.id, point: last.id })
}
/** Puts a waypoint into a drive where it adds the least distance. The end of the drive stays the end. */
export function addWaypoint(stepId: string, at: XY) {
  const from = startOf(stepId), np = { ...newPoint(at), keep: true }
  editStep<DriveStep>(stepId, (d) => {
    if (!d.points.length) { d.points.push({ ...np, slack: 0 }); return }
    const far = (a: XY, b: XY) => Math.hypot(a.x - b.x, a.y - b.y)
    let best = 0, least = Infinity
    d.points.forEach((b, i) => { const a = i ? d.points[i - 1] : from ?? b, more = far(a, at) + far(at, b) - far(a, b); if (more < least) { least = more; best = i } })
    putPoint(d, best, np)
  })
  setUI({ step: stepId, point: np.id, shape: null })
}
/** Adds a point and lets the curve on both sides of it work itself out again. */
export function putPoint(d: DriveStep, i: number, pt: PathPoint) {
  const a = d.points[i - 1], b = d.points[i]
  if (a) a.out = null; else d.startOut = null
  if (b) b.in = null
  d.points.splice(i, 0, pt)
}
/** Click the map as many times as needed; each click is another waypoint. */
export function pickWaypoints(id: string) {
  setUI({ step: id, shape: null, tool: 'select', pick: { kind: 'point', more: true, label: 'Click everywhere this drive should pass through.', done: (w) => { addWaypoint(id, w); pickWaypoints(id) } } })
}
export function movePoint(p: Project, stepId: string, pointId: string, to: XY) {
  const d = stepIn(p, stepId) as DriveStep, pt = d?.points.find((q) => q.id === pointId)
  if (!pt) return
  pt.x = to.x; pt.y = to.y
  if (pt.spot) moveSpot(p, pt.spot, { x: to.x, y: to.y })
}
export function moveSpot(p: Project, id: string, to: Partial<{ x: number; y: number; h: number | null }>) {
  const s = p.spots.find((q) => q.id === id); if (!s) return
  Object.assign(s, to)
  for (const a of p.autos) for (const st of allSteps(a.steps)) if (st.type === 'drive') for (const q of st.points) if (q.spot === id) { q.x = s.x; q.y = s.y; q.h = s.h }
}

// ---- autos ----
export function addAuto(kind: 'blank' | 'copy' | 'flip' | 'block') {
  const src = currentAuto(), W = state.project.field.width
  const name = (base: string) => { let n = base, i = 2; while (state.project.autos.some((a) => a.name === n)) n = `${base} ${i++}`; return n }
  let a: Auto = kind === 'blank' || kind === 'block' ? emptyAuto(name(kind === 'block' ? 'My block' : 'New auto')) : { id: uid(), name: name(kind === 'copy' ? `${src.name} copy` : `${src.name} flipped`), start: { ...src.start }, steps: fresh(src.steps) }
  if (kind === 'block') a.start = pose(getRun().end)
  if (kind === 'block' || (src.block && kind !== 'blank')) a.block = true
  if (kind === 'flip') {
    const v = (q: XY | null) => { if (q) q.y = -q.y }
    const check = (c: Check | null) => { if (c?.kind === 'zone') c.rect.y = W - c.rect.y }
    a.start = { x: a.start.x, y: W - a.start.y, h: -a.start.h }
    for (const s of allSteps(a.steps)) {
      if (s.type === 'drive') {
        v(s.startOut)
        if (s.aim) s.aim = { x: s.aim.x, y: W - s.aim.y, offset: -s.aim.offset }
        for (const q of s.points) { q.y = W - q.y; if (q.h !== null) q.h = -q.h; v(q.in); v(q.out); q.spot = null }
      } else if (s.type === 'if' || s.type === 'until' || s.type === 'repeat') check(s.check)
    }
  }
  edit((p) => { p.autos.push(a) })
  setUI({ autoId: a.id, step: null, point: null, time: 0, guesses: new Map() })
  return a.id
}
const pose = (s: StartState) => ({ x: s.x, y: s.y, h: s.h })
/** Turns a step (and everything in it) into a reusable block, leaving a call in its place. */
export function makeBlock(ids: string[]) {
  const a = currentAuto(), slot = findSlot(a, ids[0]), list = slot && listAt(a, slot); if (!slot || !list) return
  const from = startOf(ids[0]), block: Auto = { id: uid(), name: 'My block', start: from ? pose(from) : { ...a.start }, steps: list.filter((s) => ids.includes(s.id)), block: true }
  const call: Step = { id: uid(), type: 'call', block: block.id }
  edit((p) => { p.autos.push(structuredClone(block)); const l = listAt(autoIn(p), slot)!; l.splice(slot.index, ids.length, call) })
  setUI({ step: call.id, point: null })
}
export function deleteAuto() {
  if (!currentAuto().block && state.project.autos.filter((a) => !a.block).length < 2) return
  const id = currentAuto().id
  edit((p) => { p.autos = p.autos.filter((a) => a.id !== id); p.others = p.others.filter((o) => o.from || o.auto !== id) })
  setUI({ autoId: state.project.autos.find((a) => !a.block)!.id, step: null, point: null })
}

// ---- other robots ----
const GHOSTS = ['#ff7ad9', '#ffd84d', '#3ac9c4', '#b18cff', '#ff9f45', '#7ee2a8']
const pushOther = (p: Project, auto: string, from: Project | null = null, extra: Partial<OtherRobot> = {}) => {
  const r = (from ?? p).robot
  p.others.push({ id: uid(), name: '', color: GHOSTS.find((c) => !p.others.some((o) => o.color === c)) ?? GHOSTS[p.others.length % GHOSTS.length], auto, from: from && { ...from, others: [], field: { ...from.field, image: null, tags: [], shapes: [] } }, length: r.length, width: r.width, topSpeed: r.topSpeed, delay: 0, red: false, show: true, check: true, ...extra })
}
export function addOther(auto: string, from: Project | null = null) {
  edit((p) => pushOther(p, auto, from))
  setUI({ robots: true })
}
export const editOther = (id: string, fn: (o: OtherRobot) => void, key = '') => edit((p) => { const o = p.others.find((q) => q.id === id); if (o) fn(o) }, key)
/** With nothing else to show, start from a left-right flipped copy: a good first guess for a partner. */
export function addFlipped() {
  const back = state.ui.autoId, id = addAuto('flip')
  setUI({ autoId: back })
  addOther(id)
}
/** How many robots a full match is still missing on each side. */
export const missing = (p: Project, autoId: string) => { const o = p.others.filter((q) => !isMe(q, autoId)); return { us: Math.max(0, 2 - o.filter((q) => !q.red).length), them: Math.max(0, 3 - o.filter((q) => q.red).length) } }
/** Fills up to three robots a side: autos you have, then a flipped copy, then one that starts in the middle. */
export function fillMatch() {
  const me = state.ui.autoId, before = state.undo, was = state.project, need = missing(was, me)
  const spare = () => state.project.autos.find((a) => !a.block && a.id !== me && !state.project.others.some((o) => !o.from && !o.red && o.auto === a.id))
  for (let i = 0; i < need.us; i++) {
    let id = spare()?.id
    if (!id) {
      const hasFlip = state.project.autos.some((a) => a.name.endsWith(' flipped'))
      if (!hasFlip && !currentAuto().block) id = addAuto('flip')
      else { const a = middleAuto(state.project); edit((p) => { p.autos.push(a) }); id = a.id }
      setUI({ autoId: me })
    }
    const auto = id
    edit((p) => pushOther(p, auto))
  }
  // The other alliance runs the same autos from their side.
  const ours = [me, ...state.project.others.filter((o) => !o.red && !o.from).map((o) => o.auto)]
  edit((p) => { const busy = p.others.filter((o) => o.red && !o.from).map((o) => o.auto), free = ours.filter((a) => !busy.includes(a)); for (let i = 0; i < need.them; i++) pushOther(p, (free.length ? free : ours)[i % (free.length || ours.length)], null, { red: true, name: `Opponent ${3 - need.them + i + 1}` }) })
  // All of that is one undo.
  state = { ...state, undo: [...before.slice(-99), was] }
  setUI({ robots: true })
}
/** Starts in front of the middle of the field, clear of walls, and backs up a little. */
function middleAuto(p: Project): Auto {
  const r = p.robot, start = { x: state.project.autos[0].start.x, y: p.field.width / 2, h: 0 }
  while (start.x > r.length && hitDepth(start, r, p.field, 0.05) > 0) start.x -= 0.1
  let name = 'Middle robot', n = 2
  while (p.autos.some((a) => a.name === name)) name = `Middle robot ${n++}`
  const to = Math.max(r.length / 2, start.x - 0.8)
  return { id: uid(), name, start, steps: [{ ...makeStep('drive', p) as DriveStep, name: 'Back up', points: [newPoint({ x: to, y: start.y }, 0, 0)] }] }
}

// ---- other planners' files ----
export interface ImportResult { added: string[]; notes: string[]; robot: Imported['robot'] }
/** Brings paths in as autos of yours, or as one other robot that can run any of them. */
export async function importFiles(picked: File[], as: 'mine' | 'other'): Promise<ImportResult> {
  const files: SourceFile[] = []
  for (const f of picked) if (looksImportable(f.webkitRelativePath || f.name) && f.size < 2e7) files.push({ name: f.name, text: await f.text() })
  if (!files.length) throw new Error('No path files in there.')
  const p = state.project
  for (const f of files) {
    if (!f.name.endsWith('.json')) continue
    let whole: Project
    try { whole = readProject(f.text) } catch { continue }
    if (as === 'mine') throw new Error(`${f.name} is a StealthyPlot file. Use File, Open file for that.`)
    addOther(whole.autos.find((a) => !a.block)!.id, whole)
    return { added: whole.autos.filter((a) => !a.block).map((a) => a.name), notes: [], robot: {} }
  }
  const r = importPaths(files, as === 'mine' ? p : { ...p, autos: [] })
  if (r.autos.length) {
    if (as === 'mine') {
      edit((q) => { q.autos.push(...r.autos); q.actions.push(...r.actions) })
      setUI({ autoId: r.autos[0].id, step: null, point: null, shape: null, time: 0, playing: false, guesses: new Map() })
    } else addOther(r.autos[0].id, { ...p, robot: { ...p.robot, ...r.robot }, actions: [...p.actions, ...r.actions], autos: r.autos })
  }
  return { added: r.autos.map((a) => a.name), notes: r.notes, robot: r.robot }
}
