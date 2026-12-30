import { useDeferredValue, useMemo, useState } from 'react'
import { adjust, inUse, overshoot, type Measured, type TestId } from '../core/measured.ts'
import { ignoredTags, readReplay, replaySteps, type Replay } from '../core/replay.ts'
import { connectRobot, disconnectRobot, fetchRun, fromStart, lastAddress, outdated, showReplay, type Link } from '../link.ts'
import { download } from '../robot.ts'
import { edit, say, setUI, useApp } from '../store.ts'
import { DEG, Icon, More, useEscape } from './bits.tsx'

const day = (ms: number) => new Date(ms).toLocaleString([], { month: 'short', day: 'numeric', hour: 'numeric', minute: '2-digit' })
/** A robot without a Driver Station thinks it is 1970. */
const when = (ms: number) => (ms > 1.6e12 ? day(ms) : 'time unknown')
const openReplay = () => { const i = document.createElement('input'); i.type = 'file'; i.accept = '.json'; i.onchange = async () => { try { const f = i.files?.[0]; if (f) showReplay(readReplay(await f.text())) } catch (e) { say((e as Error).message) } }; i.click() }

/** The real robot: where it is now, what it did, and what it measured. */
export function MyRobot() {
  const s = useApp((q) => q), l = s.ui.link, r = s.ui.replay, [who, setWho] = useState(lastAddress)
  useEscape(true, () => setUI({ live: false }))
  return <section className="robots stack" aria-label="My robot">
    <h3>My robot<span /><button className="icon" aria-label="Close" onClick={() => setUI({ live: false })}><Icon n="x" /></button></h3>
    {!l ? <form className="stack" onSubmit={(e) => { e.preventDefault(); connectRobot(who) }}>
      <p className="hint">Join the robot's Wi-Fi or plug into it. This page only listens, so it can't move the robot.</p>
      <div className="row"><label className="text"><span>Team number or address</span><input value={who} onChange={(e) => setWho(e.target.value)} placeholder="1234" /></label><button className="primary">Connect</button></div></form>
      : <div className="folder"><div><b>{l.phase === 'on' ? 'Connected' : 'Looking for the robot'}</b><small>{l.phase === 'on' ? l.host : `Trying ${l.host}. This keeps trying.`}</small></div><button onClick={disconnectRobot}>{l.phase === 'on' ? 'Disconnect' : 'Stop'}</button></div>}
    {r ? <Watching r={r} /> : l?.phase === 'on' && <Now l={l} />}
    <h4>Replays<span /><button onClick={openReplay}>Open a file</button></h4>
    {l?.phase === 'on' && l.runs.length > 0 ? <div className="meets">{l.runs.map((x) => <button key={x.key} className="run" disabled={l.fetching === x.key} onClick={() => fetchRun(x.key)}><b>{x.match || `${x.time.toFixed(1)} s`}</b><span>{x.name}<small>{l.fetching === x.key ? 'Loading' : `${when(x.when)}${x.red ? ', red' : ', blue'}`}</small></span></button>)}</div>
      : <p className="hint">{l?.phase === 'on' ? 'No autos recorded yet. Run one and it shows up here.' : 'The robot keeps its last 8 autos. Connect to watch them over the plan.'}</p>}
    <h4>Measure the robot</h4>
    {l?.phase === 'on' && l.tests.length > 0 ? <Tests l={l} /> : <p className="hint">Four short tests that make the plan match your robot. Each takes under 10 seconds, fits in a 3 m square, and can be skipped. Connect to see them.</p>}
  </section>
}

function Now({ l }: { l: Link }) {
  const p = useDeferredValue(useApp((s) => s.project)), v = l.live
  if (!v) return <div className="notice">Connected, but StealthyPlot isn't sending anything. Send the robot files again and deploy.</div>
  const d = fromStart(v), good = d.off < 0.15 && Math.abs(d.turn) < 5 / DEG
  const old = outdated(p, l.project)
  return <>
    {old && <div className="notice" role="status">The autos on the robot aren't the same as the ones here. Send them and deploy to match.</div>}
    <dl className="facts">
      {!v.enabled && <div><dt>From this auto's start</dt><dd className={good ? 'clear' : 'warn'}>{d.off.toFixed(2)} m, {Math.round(Math.abs(d.turn) * DEG)}° off</dd></div>}
      <div><dt>Doing</dt><dd>{l.status || (v.enabled ? 'Driving' : 'Disabled')}{v.t !== null && `, ${v.t.toFixed(1)} s in`}</dd></div>
      <div><dt>Tags in view</dt><dd className={l.tags.length ? 'clear' : 'warn'}>{l.tags.length ? l.tags.join(', ') : v.look && v.lookAge < 1 ? 'Yes' : 'None'}</dd></div>
      <div><dt>Picked on the dashboard</dt><dd>{l.picked || 'Nothing'}</dd></div>
      <div><dt>Battery</dt><dd className={v.volts < 12 && !v.enabled ? 'warn' : ''}>{v.volts.toFixed(1)} V</dd></div>
    </dl>
    {v.red && <p className="hint">The robot is on red. It is shown turned around, to match the plan.</p>}
  </>
}

function Watching({ r }: { r: Replay }) {
  const steps = useMemo(() => replaySteps(r), [r]), bad = ignoredTags(r), auto = useApp((s) => s.project.autos.find((a) => a.id === r.auto) ?? null), at = (t: number) => setUI({ time: t, playing: false })
  const astray = auto ? Math.hypot(r.x[0] - auto.start.x, r.y[0] - auto.start.y) : 0
  const events = r.marks.filter((m) => m.kind === 'around' || m.kind === 'slip')
  return <div className="sub">
    <h4>Watching {r.name}{r.match && `, ${r.match}`}<span /><button className="icon" title="Save this replay" onClick={() => download(`${r.name.replace(/[^\w -]/g, '')} ${r.match || 'replay'}.json`, JSON.stringify(r))}><Icon n="save" /></button><button className="icon" title="Stop watching" onClick={() => setUI({ replay: null })}><Icon n="x" /></button></h4>
    <p className="hint"><i className="real" /> is where it really was. Took {r.time.toFixed(1)} of {r.limit} s{r.volts !== null && `, battery down to ${r.volts.toFixed(1)} V`}.{r.red && ' It was on red, so it is shown turned around.'}</p>
    {astray > 0.25 && <div className="notice">It started {astray.toFixed(1)} m away from this auto's start.</div>}
    <table><thead><tr><th>Step</th><th>Planned</th><th>Took</th><th>Off line</th></tr></thead><tbody>{steps.map((s, i) => { const late = s.t1 - s.t0 - s.planned; return <tr key={i} onClick={() => at(s.off > 0.15 ? s.offAt : s.t0)}>
      <td><button onClick={() => at(s.off > 0.15 ? s.offAt : s.t0)}>{s.name || 'Drive'}</button>{s.note && <small>{s.note}</small>}{s.past > 0.05 && <small>{Math.round(s.past * 100)} cm past the end</small>}</td><td>{s.planned.toFixed(1)} s</td><td className={s.kind === 'drive' && late > 0.4 ? 'warn' : ''}>{(s.t1 - s.t0).toFixed(1)} s</td><td className={s.off > 0.15 ? 'warn' : ''}>{s.kind === 'drive' ? `${Math.round(s.off * 100)} cm` : ''}</td></tr> })}</tbody></table>
    {steps.some((s) => s.past > 0.05) && <p className="hint">It couldn't stop in time. Do the <b>speeding up and stopping</b> and <b>reaction delay</b> tests below, or lower "How hard to drive" in the Robot screen.</p>}
    {events.length > 0 && <div className="meets">{events.map((m, i) => <button key={i} onClick={() => at(m.t)}><b>{m.t.toFixed(1)} s</b><span>{m.kind === 'slip' ? 'Noticed it was stuck or its wheels were spinning' : 'Went around something'}</span></button>)}</div>}
    <p className="hint">{bad === null ? 'It used no tag readings.' : bad < 0.01 ? 'It believed every tag reading.' : `It ignored ${Math.max(1, Math.round(bad * 100))}% of the tag readings, shown in red on the map.`}</p>
  </div>
}

const WHAT: Record<TestId, string> = {
  DELAY: 'Rolls 20 cm back and forth. Helps against overshooting.',
  WHEELS: 'Turns slowly, three times. Fixes distances that are always a bit off.',
  SPIN: 'Spins fast for a second.',
  RUN: 'Drives straight ahead and stops hard. Matters most against overshooting.',
}
function Tests({ l }: { l: Link }) {
  const m = l.measured, any = Object.keys(m).length > 0
  return <>
    <p className="hint">Pick one under StealthyPlot Auto on the dashboard and enable autonomous, with a hand on the disable key. Skip any you like, in any order. Test on carpet, since other floors are more slippery.</p>
    <p className="hint">Your space is set to <b>{l.space} × {l.space} m</b>. Change <b>StealthyPlot space (m)</b> on the dashboard.</p>
    <ol className="tests">{l.tests.map((t, i) => { const fits = t.needs <= l.space + 1e-6, done = m[t.id]; return <li key={t.id} className={fits || done ? '' : 'off'}>
      <b>{i + 1}. {t.name[0].toUpperCase() + t.name.slice(1)}</b><em className={done ? 'clear' : fits ? '' : 'warn'}>{done ? 'Done' : fits ? 'Not done' : "Doesn't fit"}</em>
      <small>{WHAT[t.id]} Needs {t.needs} × {t.needs} m, {t.id === 'RUN' ? 'starting with its back at one edge.' : 'starting in the middle.'}</small></li> })}</ol>
    {any && <Numbers m={m} />}
  </>
}

function Numbers({ m }: { m: Measured }) {
  const r = useApp((s) => s.project.robot), t = useApp((s) => s.project.tuning), a = useMemo(() => adjust(r, t, m), [r, t, m]), done = inUse(a)
  const past = m.RUN ? overshoot(m.RUN, r) : 0
  return <div className="sub">
    {a.list.length > 0 && <table><thead><tr><th>Number</th><th>Now</th><th>Measured</th></tr></thead><tbody>{a.list.map((f) => <tr key={f.label}><td>{f.label}</td><td>{f.from.toFixed(f.dp)}</td><td><b>{f.to.toFixed(f.dp)}</b> {f.unit}</td></tr>)}</tbody></table>}
    {m.RUN && <p className="hint">{past > 0.02 ? `With the numbers it had, a drive at full speed would slide about ${Math.round(past * 100)} cm past its end.` : 'It stops as hard as autos ask it to.'}{!m.RUN.gyro && " The gyro couldn't check for sliding yet. Drive around hard for a bit and repeat test 4 to be sure."}</p>}
    {m.SPIN && !m.RUN && <p className="hint">Turning inertia also needs the speeding up and stopping test.</p>}
    {a.notes.length > 0 && <More title="Read this first" open>{a.notes.map((n) => <p key={n} className="hint">{n}</p>)}</More>}
    {a.list.length > 0 && (done ? <p className="ok">The planner uses these numbers. Send to robot so it does too.</p> : <button className="primary" onClick={() => edit((q) => { Object.assign(q.robot, a.robot); Object.assign(q.tuning, a.tuning) })}>Use these numbers</button>)}</div>
}
