import { useEffect, useMemo, useRef } from 'react'
import { describeGap } from '../core/conflicts.ts'
import { replaySteps } from '../core/replay.ts'
import { getEnd, getMeetings, getRoutes, getRun, getState, setUI, useApp } from '../store.ts'
import { Icon } from './bits.tsx'

export function Timeline() {
  const s = useApp((q) => q), run = getRun(s), routes = getRoutes(s), limit = s.project.autoSeconds, last = getEnd(s), meetings = getMeetings(s)
  const span = Math.max(limit, last) * 1.02, bar = useRef<HTMLDivElement>(null)
  useEffect(() => {
    if (!s.ui.playing) return
    let last = performance.now(), id = 0
    const tick = (now: number) => {
      const st = getState(), end = getEnd(), t = st.ui.time + (now - last) / 1000; last = now
      if (t >= end) setUI({ time: end, playing: false }); else { setUI({ time: t }); id = requestAnimationFrame(tick) }
    }
    id = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(id)
  }, [s.ui.playing])
  const scrub = (e: React.PointerEvent) => { const b = bar.current!.getBoundingClientRect(); setUI({ playing: false, time: Math.max(0, Math.min(last, ((e.clientX - b.left) / b.width) * span)) }) }
  const pct = (t: number) => `${(t / span) * 100}%`
  const over = run.time > limit, rep = s.ui.replay, did = useMemo(() => (rep ? replaySteps(rep) : []), [rep])
  return <footer className="timeline">
    <div className="transport">
      <button className="icon" title="Back to start" onClick={() => setUI({ time: 0, playing: false })}><Icon n="back" /></button>
      <button className="play" title="Play or pause (Space)" onClick={togglePlay}><Icon n={s.ui.playing ? 'pause' : 'play'} s={18} /></button>
      <div className="clock"><b>{s.ui.time.toFixed(2)}</b><span className={over ? 'bad' : ''}>{run.time.toFixed(2)} of {limit} s</span></div>
    </div>
    <div className={`bar ${rep ? 'two' : ''}`} ref={bar} onPointerDown={(e) => { e.currentTarget.setPointerCapture(e.pointerId); scrub(e) }} onPointerMove={(e) => e.buttons && scrub(e)}>
      {[0, 1].map((tr) => <div key={tr} className={`track t${tr}`}>{run.spans.filter((q) => q.track === tr).map((q, i) => {
        const id = q.owner ?? q.stepId
        return <button key={q.key + i} className={`${q.kind} ${s.ui.step === id ? 'on' : ''}`} style={{ left: pct(q.t0), width: `max(3px, ${pct(q.t1 - q.t0)})`, ['--c' as string]: q.color }} title={`${q.label}: ${(q.t1 - q.t0).toFixed(2)} s`} onClick={() => setUI({ step: id, point: null, shape: null })}><span>{q.label}</span></button>
      })}</div>)}
      {rep && <div className="track real" title="What the robot really did">{did.map((q, i) => <button key={i} style={{ left: pct(q.t0), width: `max(3px, ${pct(q.t1 - q.t0)})` }} title={`${q.name || 'Drive'}: really took ${(q.t1 - q.t0).toFixed(2)} s`} onClick={() => setUI({ time: q.t0, playing: false })}><span>{q.name}</span></button>)}{rep.marks.filter((m) => m.kind === 'slip' || m.kind === 'around').map((m, i) => <em key={i} style={{ left: pct(m.t) }} />)}</div>}
      <div className="ticks">{Array.from({ length: Math.floor(span) + 1 }, (_, i) => i).filter((i) => i % (span > 40 ? 10 : span > 22 ? 5 : 1) === 0).map((i) => <i key={i} style={{ left: pct(i) }}>{i % 5 === 0 ? i : ''}</i>)}</div>
      {run.decisions.filter((d) => !d.owner).map((d, i) => <em key={i} className="fork" style={{ left: pct(d.t) }} title="Decision" />)}
      {meetings.map((c, i) => <button key={i} className={`meet ${c.gap < 0.075 ? 'hit' : ''}`} style={{ left: pct(c.t0), width: `max(5px, ${pct(c.t1 - c.t0)})` }} title={`${c.first?.name ?? 'You'} and ${c.second.name}: same spot, ${describeGap(c.gap)}`} onPointerDown={(e) => e.stopPropagation()} onClick={() => setUI({ time: c.t, playing: false, robots: true, live: false })} />)}
      <div className="limit" style={{ left: pct(limit) }} />
      <div className="head" style={{ left: pct(s.ui.time) }} />
    </div>
    {routes.length > 1 && <label className="routes"><span>Route</span><select aria-label="Route to preview" value={routes.findIndex((r) => [...r.choices].every(([k, v]) => run.decisions.find((d) => d.stepId === k)?.result === v))} onChange={(e) => setUI({ guesses: new Map(routes[+e.target.value].choices), time: 0 })}>
      {routes.map((r, i) => <option key={i} value={i}>{[...r.choices.values()].map((v) => (v ? 'Yes' : 'No')).join(', ') || 'Only route'}: {r.run.time.toFixed(1)} s</option>)}</select></label>}
  </footer>
}
export const togglePlay = () => { const st = getState(), end = getEnd(); setUI(st.ui.playing ? { playing: false } : { playing: true, time: st.ui.time >= end - 0.01 ? 0 : st.ui.time }) }
