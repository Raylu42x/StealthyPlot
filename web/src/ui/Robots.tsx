import { describeGap } from '../core/conflicts.ts'
import type { OtherRobot } from '../core/types.ts'
import { addFlipped, addOther, edit, editOther, fillMatch, getMeetings, getState, isMe, missing, setUI, useApp } from '../store.ts'
import { Icon, More, Num, Select, Text, Toggle, useEscape } from './bits.tsx'

/** Other autos drawn on the same map, and where the robots get in each other's way. */
export function Robots() {
  const s = useApp((q) => q), p = s.project, mine = p.autos.filter((a) => !a.block), rest = mine.filter((a) => a.id !== s.ui.autoId && !p.others.some((o) => !o.from && !o.red && o.auto === a.id))
  const meetings = getMeetings(s), need = missing(p, s.ui.autoId), checking = p.others.some((o) => o.check && o.show)
  useEscape(true, () => setUI({ robots: false }))
  return <section className="robots stack" aria-label="Other robots">
    <h3>Other robots<span /><button className="icon" aria-label="Close" onClick={() => setUI({ robots: false })}><Icon n="x" /></button></h3>
    {!p.others.length && <p className="hint">Draw other autos on top of this one, to compare them or to see all six robots of a match at once.</p>}
    {([['Our alliance', false], ['Other alliance', true]] as const).map(([title, red]) => { const side = p.others.filter((o) => o.red === red); return side.length > 0 && <div key={title} className="side"><h4>{title}</h4>{side.map((o) => <Row key={o.id} o={o} />)}</div> })}
    <div className="btns"><button onClick={() => (rest[0] ? addOther(rest[0].id) : addFlipped())}><Icon n="plus" />Add a robot</button>
      {rest.length > 1 && <button onClick={() => rest.forEach((a) => addOther(a.id))}>Show all my autos</button>}<button onClick={() => setUI({ dialog: 'import-other' })}>Open a file</button>{need.us + need.them > 0 && <button onClick={fillMatch} title="Adds robots until there are three on each side">Fill a 3v3 match</button>}</div>
    {p.others.length > 0 && <>
      <div className="grid2"><Num label="Buffer before and after" unit="s" value={p.buffer} min={0} max={10} step={0.25} set={(v) => edit((q) => { q.buffer = v! })} hint="How early or late a robot might be. Two robots in the same spot within this time count as a conflict." /></div>
      {checking && <div className="meets" role="status">{meetings.length ? meetings.map((c, i) => <button key={i} className={c.gap < 0.075 ? 'hit' : ''} onClick={() => setUI({ time: c.t, playing: false })}><b>{c.t.toFixed(1)} s</b><span>{c.first?.name ?? 'You'} and {c.second.name}: same spot, {describeGap(c.gap)}</span></button>) : <p className="clear">No conflicts on the routes shown.</p>}</div>}
    </>}
  </section>
}

function Row({ o }: { o: OtherRobot }) {
  const s = useApp((q) => q), p = s.project, autos = (o.from ?? p).autos.filter((a) => !a.block), set = (fn: (o: OtherRobot) => void) => editOther(o.id, fn), editing = isMe(o, s.ui.autoId)
  return <div className="sub">
    <div className="row"><input type="color" aria-label="Color" value={o.color} onChange={(e) => editOther(o.id, (q) => { q.color = e.target.value }, 'color' + o.id)} />
      <select aria-label="Auto for this robot" value={o.auto} onChange={(e) => set((q) => { q.auto = e.target.value })}>{autos.map((a) => <option key={a.id} value={a.id}>{a.name}</option>)}</select>
      <button className={`icon ${o.show ? '' : 'dim'}`} aria-pressed={o.show} title={o.show ? 'Hide' : 'Show'} onClick={() => set((q) => { q.show = !q.show })}><Icon n="eye" /></button>
      <button className="icon" title="Remove" onClick={() => edit((q) => { q.others = q.others.filter((x) => x.id !== o.id) })}><Icon n="trash" /></button></div>
    {editing ? <p className="hint">Hidden while you edit this auto.</p> : <>
      <More title={`${o.name ? o.name + ', ' : ''}${o.length.toFixed(2)} × ${o.width.toFixed(2)} m${o.delay ? `, starts ${o.delay} s late` : ''}${o.check ? '' : ', conflicts off'}`}>
        <Toggle label="Check for conflicts" on={o.check} set={(v) => set((q) => { q.check = v })} hint="Turn off when you are only comparing paths for the same robot." />
        <div className="grid3"><Num label="Length" unit="m" value={o.length} min={0.2} max={2} step={0.05} set={(v) => set((q) => { q.length = v! })} /><Num label="Width" unit="m" value={o.width} min={0.2} max={2} step={0.05} set={(v) => set((q) => { q.width = v! })} /><Num label="Top speed" unit="m/s" value={o.topSpeed} min={0.5} max={8} set={(v) => set((q) => { q.topSpeed = v! })} /></div>
        <div className="grid2"><Num label="Waits first" unit="s" value={o.delay} min={0} step={0.25} set={(v) => set((q) => { q.delay = v! })} /><Select label="Alliance" value={o.red ? 'red' : 'us'} set={(v) => set((q) => { q.red = v === 'red' })} options={[['us', 'Ours'], ['red', 'The other one']]} /></div>
        <Text label="Name" value={o.name} placeholder="Same as the auto" set={(v) => set((q) => { q.name = v.trim() })} />
        {!o.from && <button onClick={() => { const st = getState(); if (!st.project.others.some((q) => isMe(q, st.ui.autoId))) addOther(st.ui.autoId); setUI({ autoId: o.auto, step: null, point: null, shape: null, guesses: new Map() }) }}>Edit this auto</button>}
      </More></>}
  </div>
}
