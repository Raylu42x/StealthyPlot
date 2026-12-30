// The live connection to the robot. It only listens, so nothing here can move it.
// The topic names and the order of the live numbers must match RobotLink.java and tell() in StealthyPlot.java.
import { readMeasured, type Measured, type TestId } from './core/measured.ts'
import { choicesOf, readReplay, type Replay } from './core/replay.ts'
import type { Pose, Project, XY } from './core/types.ts'
import { hostsFor, NtClient } from './nt.ts'
import { robotJson } from './robot.ts'
import { currentAuto, getState, say, setUI } from './store.ts'

export interface Live { pose: Pose; speed: number; red: boolean; enabled: boolean; /** seconds into an auto, or null */ t: number | null; to: XY | null; look: XY | null; lookAge: number; lookOk: boolean; volts: number }
export interface Test { id: TestId; name: string; needs: number }
export interface RunInfo { key: string; name: string; when: number; match: string; red: boolean; time: number }
export interface Link {
  phase: 'looking' | 'on'; host: string
  live: Live | null; tags: number[]; status: string; picked: string
  /** of the autos file on the robot */
  project: string
  runs: RunInfo[]; measured: Measured
  /** the measuring tests, and the clear square there is for them in meters */
  space: number; tests: Test[]
  /** the recording being fetched */
  fetching: string | null
  /** where it has been in the last few seconds */
  trail: XY[]
}

const T = '/StealthyPlot/', PICKED = '/SmartDashboard/StealthyPlot Auto/active'
const TOPICS = [...['live', 'tagsNow', 'status', 'project', 'runList', 'measured', 'measureTests'].map((x) => T + x), PICKED]
const KEY = 'stealthyplot.robot'
export const lastAddress = () => { try { return localStorage.getItem(KEY) ?? '' } catch { return '' } }

let client: NtClient | null = null
const change = (u: Partial<Link>) => { const l = getState().ui.link; if (l) setUI({ link: { ...l, ...u } }) }
const nothing = { live: null, tags: [], status: '', picked: '', project: '', runs: [], measured: {}, space: 0, tests: [], fetching: null, trail: [] }

export function connectRobot(who: string) {
  const hosts = hostsFor(who)
  if (!hosts.length) { say('Type your team number, or the robot\'s address.'); return }
  disconnectRobot()
  try { localStorage.setItem(KEY, who.trim()) } catch { /* only costs typing it again */ }
  setUI({ link: { phase: 'looking', host: who.trim(), ...nothing } })
  client = new NtClient(hosts, {
    open: (host) => change({ phase: 'on', host, ...nothing }),
    close: () => change({ phase: 'looking', live: null, fetching: null, trail: [] }),
    value: take,
  })
  for (const t of TOPICS) client.want(t)
}
export function disconnectRobot() { client?.stop(); client = null; if (getState().ui.link) setUI({ link: null }) }

export function readLive(v: unknown): Live | null {
  if (!Array.isArray(v) || v.length < 14) return null
  const [x, y, h, speed, red, on, t, toX, toY, lx, ly, age, ok, volts] = v as number[]
  if (![x, y, h].every(Number.isFinite)) return null
  const spot = (a: number, b: number) => (Number.isFinite(a) && Number.isFinite(b) ? { x: a, y: b } : null)
  return { pose: { x, y, h }, speed, red: red === 1, enabled: on === 1, t: t < 0 ? null : t, to: spot(toX, toY), look: age < 0 ? null : spot(lx, ly), lookAge: age, lookOk: ok === 1, volts }
}
export function readRuns(text: string): RunInfo[] {
  try { const l = JSON.parse(text); return Array.isArray(l) ? l.filter((r) => typeof r?.key === 'string' && typeof r.name === 'string') : [] } catch { return [] }
}

function take(topic: string, v: unknown) {
  const l = getState().ui.link
  if (!l) return
  if (topic === T + 'live') {
    const live = readLive(v), last = l.trail[l.trail.length - 1]
    if (live && (!last || Math.hypot(live.pose.x - last.x, live.pose.y - last.y) > 0.03)) change({ live, trail: [...l.trail.slice(-250), { x: live.pose.x, y: live.pose.y }] })
    else change({ live })
  } else if (topic === T + 'tagsNow') change({ tags: Array.isArray(v) ? v as number[] : [] })
  else if (topic === T + 'status') change({ status: String(v) })
  else if (topic === T + 'project') change({ project: String(v) })
  else if (topic === T + 'runList') change({ runs: readRuns(String(v)) })
  else if (topic === T + 'measured') change({ measured: readMeasured(String(v)) })
  else if (topic === T + 'measureTests') { try { const m = JSON.parse(String(v)); if (Array.isArray(m.tests)) change({ space: +m.space, tests: m.tests }) } catch { /* the list just stays away */ } }
  else if (topic === PICKED) change({ picked: String(v) })
  else if (topic.startsWith(T + 'runs/') && topic === T + 'runs/' + l.fetching) {
    client?.drop(topic); change({ fetching: null })
    try { showReplay(readReplay(String(v))) } catch (e) { say((e as Error).message) }
  }
}
export function fetchRun(key: string) { const old = getState().ui.link?.fetching; if (old) client?.drop(`${T}runs/${old}`); change({ fetching: key }); client?.want(`${T}runs/${key}`) }

/** Draws a recording over the auto it came from, on the route the robot took. */
export function showReplay(r: Replay) {
  const p = getState().project, auto = p.autos.find((a) => a.id === r.auto) ?? p.autos.find((a) => a.name === r.name && !a.block)
  setUI({ replay: r, time: 0, playing: false, step: null, point: null, live: true, robots: false, ...(auto ? { autoId: auto.id, guesses: choicesOf(p, auto, r) } : {}) })
  if (!auto) say(`"${r.name}" isn't in these autos any more, so there is no plan to compare with.`)
}

/** The same number Java's String.hashCode gives. */
export function hash(s: string) { let h = 0; for (let i = 0; i < s.length; i++) h = (Math.imul(h, 31) + s.charCodeAt(i)) | 0; return String(h) }
let same: { p?: Project; h?: string } = {}
/** True when the autos on the robot aren't the ones on screen. */
export function outdated(p: Project, onRobot: string) { if (same.p !== p) same = { p, h: hash(robotJson(p)) }; return onRobot !== '' && onRobot !== same.h }

/** How far the robot is from where the auto on screen begins. */
export function fromStart(l: Live) {
  const s = currentAuto().start, turn = Math.atan2(Math.sin(l.pose.h - s.h), Math.cos(l.pose.h - s.h))
  return { off: Math.hypot(l.pose.x - s.x, l.pose.y - s.y), turn }
}
