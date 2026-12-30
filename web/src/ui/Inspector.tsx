import { chainWith, optimizeChain, routeAround } from '../core/optimize.ts'
import { joinTargets, missedEvents } from '../core/join.ts'
import { allSteps, needsGuess } from '../core/flow.ts'
import { uid, type ActionStep, type CallStep, type Check, type DriveStep, type FieldShape, type IfStep, type PathPoint, type Pose, type RejoinStep, type RepeatStep, type Step, type TogetherStep, type UntilStep, type WaitStep } from '../core/types.ts'
import { addAuto, currentAuto, deleteStep, endGroup, makeBlock, duplicateStep, edit, editStep, findSlot, autoIn, getState, listAt, moveSpot, moveStep, movePoint, linkOf, newPoint, pickRejoin, pickWaypoints, say, setUI, startOf, stepIn, useApp } from '../store.ts'
import { Args, DEG, Icon, More, Num, Select, Text, Toggle } from './bits.tsx'

export function CheckEditor({ check, set, optional, allowFinish }: { check: Check | null; set: (c: Check | null) => void; optional?: boolean; allowFinish?: boolean }) {
  const p = useApp((s) => s.project)
  const kinds: [string, string][] = [['condition', 'A sensor or robot check'], ['timeLeft', 'Time left on the clock'], ['tag', 'Cameras see an AprilTag'], ['zone', 'Robot is inside an area']]
  if (allowFinish) kinds.splice(2, 0, ['canFinish', 'Enough time to finish this'])
  if (optional) kinds.unshift(['none', 'Nothing, just count'])
  const make = (k: string): Check | null => k === 'none' ? null : k === 'condition' ? { kind: 'condition', id: p.conditions[0]?.id ?? '' } : k === 'timeLeft' ? { kind: 'timeLeft', seconds: 5 } : k === 'canFinish' ? { kind: 'canFinish', spare: 0.5 } : k === 'tag' ? { kind: 'tag', tag: 0 } : { kind: 'zone', rect: { x: p.field.length / 2, y: p.field.width / 2, w: 2, h: 2 } }
  return <>
    <Select label={optional ? 'Keep going while' : 'Ask'} value={check?.kind ?? 'none'} set={(k) => set(make(k))} options={kinds} />
    {check?.kind === 'condition' && <div className="row"><Select label="Which check" value={check.id} set={(id) => set({ ...check, id })} options={[...(p.conditions.some((c) => c.id === check.id) ? [] : [['', 'Pick one'] as [string, string]]), ...p.conditions.map((c) => [c.id, c.name] as [string, string])]} /><button className="ghost" onClick={() => setUI({ dialog: 'actions' })}>Edit list</button></div>}
    {check?.kind === 'timeLeft' && <Num label="More than" unit="s left" value={check.seconds} set={(v) => set({ ...check, seconds: v ?? 0 })} min={0} step={0.5} />}
    {check?.kind === 'canFinish' && <Num label="With at least" unit="s spare" value={check.spare} set={(v) => set({ ...check, spare: v ?? 0 })} min={0} hint="The robot re-plans the Yes side from where it is and compares it to the clock." />}
    {check?.kind === 'tag' && <Num label="Tag number (0 = any)" value={check.tag} set={(v) => set({ ...check, tag: Math.round(v ?? 0) })} min={0} step={1} dp={0} />}
    {check?.kind === 'zone' && <button className="ghost" onClick={() => setUI({ pick: { kind: 'rect', label: 'Drag a box on the map', done: (a, b) => set({ ...check, rect: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, w: Math.abs(a.x - b.x), h: Math.abs(a.y - b.y) } }) } })}>Draw the area on the map</button>}
    {check && <Toggle label="Flip the answer (not)" on={!!check.not} set={(v) => set({ ...check, not: v })} />}
  </>
}

const pct = { unit: '%', scale: 100, min: 0, max: 100, step: 5, dp: 0 }

function PointEditor({ d, pt }: { d: DriveStep; pt: PathPoint }) {
  const p = useApp((s) => s.project), i = d.points.indexOf(pt), last = i === d.points.length - 1
  const change = (fn: (q: PathPoint) => void) => editStep<DriveStep>(d.id, (s) => fn(s.points.find((q) => q.id === pt.id)!))
  const spot = p.spots.find((s) => s.id === pt.spot)
  return <section className="stack">
    <h4>{last ? 'End point' : `Waypoint ${i + 1}`}<span /><button className="icon" title="Delete point" onClick={() => { editStep<DriveStep>(d.id, (s) => { s.points = s.points.filter((q) => q.id !== pt.id) }); setUI({ point: null }) }}><Icon n="trash" /></button></h4>
    <div className="grid3">
      <Num label="X" unit="m" value={pt.x} set={(v) => edit((q) => movePoint(q, d.id, pt.id, { x: v!, y: pt.y }))} step={0.05} dp={3} />
      <Num label="Y" unit="m" value={pt.y} set={(v) => edit((q) => movePoint(q, d.id, pt.id, { x: pt.x, y: v! }))} step={0.05} dp={3} />
      <Num label="Facing" unit="°" scale={DEG} value={pt.h} empty="any" set={(v) => edit((q) => { (stepIn(q, d.id) as DriveStep).points[i].h = v; if (pt.spot) moveSpot(q, pt.spot, { h: v }) })} step={15} dp={1} hint="Leave empty to keep turning toward the next point's angle." />
    </div>
    <More title="More for this point">
      <Num label="Speed limit here" unit="m/s" value={pt.speed} empty="none" min={0.05} set={(v) => change((q) => { q.speed = v })} />
      {!last && <Num label="Optimizer may move it" unit="m" value={pt.slack} min={0} max={2} step={0.05} set={(v) => change((q) => { q.slack = v ?? 0 })} />}
      {(pt.in || pt.out) && <button className="ghost" onClick={() => change((q) => { q.in = null; q.out = null })}>Reset to an automatic curve</button>}
      <Select label="Linked spot" value={pt.spot ?? ''} options={[['', 'Not linked'], ...p.spots.map((s) => [s.id, s.name] as [string, string]), ['new', 'Save as a new spot']]} set={(v) => edit((q) => {
        const x = (stepIn(q, d.id) as DriveStep).points[i]
        if (v === 'new') { const s = { id: uid(), name: `Spot ${q.spots.length + 1}`, x: x.x, y: x.y, h: x.h }; q.spots.push(s); x.spot = s.id } else { x.spot = v || null; const s = q.spots.find((z) => z.id === v); if (s) { x.x = s.x; x.y = s.y; x.h = s.h } }
      })} />
      {spot && <Text label="Spot name" value={spot.name} set={(v) => edit((q) => { q.spots.find((z) => z.id === spot.id)!.name = v })} />}
      {spot && <p className="hint">Every drive that uses this spot moves with it.</p>}
    </More>
  </section>
}

export function makeFaster(d: DriveStep) {
  const { project: p } = getState(), c = chainWith(p, currentAuto(), d.id), from = c && startOf(c.list[0].id); if (!c || !from) return
  const r = optimizeChain(from, c.list, c.after, p.robot, p.field, 700 * Math.min(3, c.list.length))
  edit((q) => { for (const n of r.drives) Object.assign(stepIn(q, n.id)!, n) })
  const saved = r.before - r.after
  say(!r.clear ? 'Could not find a path clear of the walls. Try "Go around walls".' : saved > 0.005 ? `${c.list.length > 1 ? `Shaped ${c.list.length} joined drives together. ` : ''}${saved.toFixed(2)} s faster: ${r.before.toFixed(2)} s is now ${r.after.toFixed(2)} s.` : saved < -0.005 ? `Now clear of the walls, ${(-saved).toFixed(2)} s longer.` : 'Already as fast as it gets for these points.')
}
export function goAround(d: DriveStep) {
  const from = startOf(d.id), { project: p } = getState(); if (!from || !d.points.length) return
  editStep<DriveStep>(d.id, (s) => {
    // Keep the points that matter (placed by hand, linked, angled, or limited) and route between them.
    const keep = s.points.filter((q, i) => i === s.points.length - 1 || q.keep || q.spot || q.h !== null || q.speed !== null)
    const out: PathPoint[] = []; let at: Pose = from
    for (const k of keep) { for (const v of routeAround(at, k, p.robot, p.field) ?? []) out.push(newPoint(v)); out.push({ ...k, in: null, out: null }); at = { ...at, x: k.x, y: k.y } }
    s.points = out; s.startOut = null
  })
  const next = stepIn(getState().project, d.id) as DriveStep
  makeFaster(next)
}

function Drive({ d }: { d: DriveStep }) {
  const s = useApp((q) => q), p = s.project
  const pt = d.points.find((q) => q.id === s.ui.point) ?? d.points[d.points.length - 1]
  const set = (fn: (q: DriveStep) => void) => editStep<DriveStep>(d.id, fn), link = linkOf(d.id)
  return <>
    <Text label="Name" value={d.name} set={(v) => set((q) => { q.name = v })} />
    {!d.points.length ? <button className="primary" onClick={() => setUI({ pick: { kind: 'point', label: 'Click where the robot should go', done: (a) => { const n = newPoint(a, null, 0); set((q) => { q.points.push(n) }); setUI({ point: n.id }) } } })}><Icon n="pin" />Pick on the map</button>
      : <div className="btns"><button className="primary" onClick={() => makeFaster(d)}><Icon n="fast" />Make it faster</button><button onClick={() => goAround(d)}>Go around walls</button></div>}
    {d.points.length > 0 && <section className="stack">
      <h4>Waypoints<span /><button className="icon" title="Add waypoints" aria-label="Add waypoints" onClick={() => pickWaypoints(d.id)}><Icon n="plus" /></button></h4>
      {d.points.length > 1 ? <div className="chips" role="group" aria-label="Points in this drive">{d.points.map((q, i) => <button key={q.id} className={q === pt ? 'on' : ''} aria-pressed={q === pt} onClick={() => setUI({ point: q.id })}>{i === d.points.length - 1 ? 'End' : i + 1}</button>)}</div>
        : <p className="hint">Add as many as you need to steer around things. The robot passes through them without stopping.</p>}
    </section>}
    {pt && <PointEditor d={d} pt={pt} />}
    <section className="stack">
      <h4>Actions on the way<span /><button className="icon" title="Add an action" onClick={() => { if (!p.actions.length) setUI({ dialog: 'actions' }); else set((q) => { q.events.push({ id: uid(), action: p.actions[0].id, at: 0.5, to: null }) }) }}><Icon n="plus" /></button></h4>
      {d.events.map((e) => {
        const ch = (fn: (x: typeof e) => void) => set((q) => fn(q.events.find((x) => x.id === e.id)!))
        return <div key={e.id} className="sub">
          <div className="row"><Select label="Action" value={e.action} set={(v) => ch((x) => { x.action = v; x.args = null })} options={p.actions.map((a) => [a.id, a.name])} /><button className="icon" title="Remove" onClick={() => set((q) => { q.events = q.events.filter((x) => x.id !== e.id) })}><Icon n="x" /></button></div>
          <Args params={p.actions.find((a) => a.id === e.action)?.fn?.params ?? []} value={e.args ?? p.actions.find((a) => a.id === e.action)?.args ?? []} set={(v) => ch((x) => { x.args = v })} />
          <div className="grid2"><Num label="Start at" {...pct} value={e.at} set={(v) => ch((x) => { x.at = v!; if (x.to !== null) x.to = Math.max(x.to, v!) })} /><Num label="Hold until" {...pct} value={e.to} empty="done" set={(v) => ch((x) => { x.to = v === null ? null : Math.max(v, x.at) })} /></div>
        </div>
      })}
      {!d.events.length && <p className="hint">Run something while driving, like an intake. You can also use the lightning tool on the path.</p>}
    </section>
    <More title="More for this drive">
      <Select label="At the end" value={d.endSpeed > 0 ? 'speed' : d.halt ? 'stop' : 'auto'} options={[['auto', 'Flow into the next drive, if there is one'], ['stop', 'Always stop'], ['speed', 'Keep moving at a set speed']]} set={(v) => set((q) => { q.endSpeed = v === 'speed' ? 2 : 0; if (v === 'stop') q.halt = true; else delete q.halt })} />
      {link && <p className="hint">{link.speed > 0 ? `Flows into "${link.next.name}" at ${link.speed.toFixed(1)} m/s.` : `Stops before "${link.next.name}", because that is quicker here than swinging around.`}</p>}
      {d.endSpeed > 0 && <Num label="Speed at the end" unit="m/s" value={d.endSpeed} min={0.1} set={(v) => set((q) => { q.endSpeed = v! })} />}
      <Toggle label="Keep facing a spot (shoot while moving)" on={!!d.aim} set={(v) => { if (!v) set((q) => { q.aim = null }); else setUI({ pick: { kind: 'point', label: 'Click the spot to keep facing', done: (a) => set((q) => { q.aim = { ...a, offset: 0 } }) } }) }} />
      {d.aim && <Num label="Shooter angle on the robot" unit="°" scale={DEG} value={d.aim.offset} step={90} dp={0} set={(v) => set((q) => { q.aim!.offset = v! })} hint="0 if the shooter points forward, 180 if it points backward." />}
      <div className="grid2"><Num label="Top speed" unit="m/s" value={d.maxSpeed} empty="full" min={0.1} set={(v) => set((q) => { q.maxSpeed = v })} /><Num label="Acceleration" unit="m/s²" value={d.maxAccel} empty="full" min={0.1} set={(v) => set((q) => { q.maxAccel = v })} /></div>
      <h4>Speed zones<span /><button className="icon" title="Add a zone" onClick={() => set((q) => { q.zones.push({ id: uid(), from: 0.4, to: 0.6, maxSpeed: 1.5, maxAccel: null, maxSpin: null }) })}><Icon n="plus" /></button></h4>
      {d.zones.map((z) => {
        const ch = (fn: (x: typeof z) => void) => set((q) => fn(q.zones.find((x) => x.id === z.id)!))
        return <div key={z.id} className="sub">
          <div className="row"><Num label="From" {...pct} value={z.from} set={(v) => ch((x) => { x.from = v! })} /><Num label="To" {...pct} value={z.to} set={(v) => ch((x) => { x.to = v! })} /><button className="icon" title="Remove" onClick={() => set((q) => { q.zones = q.zones.filter((x) => x.id !== z.id) })}><Icon n="x" /></button></div>
          <div className="grid3"><Num label="Speed" unit="m/s" value={z.maxSpeed} empty="full" min={0.05} set={(v) => ch((x) => { x.maxSpeed = v })} /><Num label="Accel" unit="m/s²" value={z.maxAccel} empty="full" min={0.1} set={(v) => ch((x) => { x.maxAccel = v })} /><Num label="Turning" unit="°/s" scale={DEG} value={z.maxSpin} empty="full" min={3} dp={0} step={30} set={(v) => ch((x) => { x.maxSpin = v })} /></div>
        </div>
      })}
      <Toggle label="Find another way if blocked or knocked off course" on={d.reroute} set={(v) => set((q) => { q.reroute = v })} />
      <Num label="Give up after the plan plus" unit="s" value={d.patience} min={0.1} set={(v) => set((q) => { q.patience = v! })} hint="So a blocked robot moves on instead of pushing forever." />
    </More>
  </>
}

function Rejoin({ r }: { r: RejoinStep }) {
  const s = useApp((q) => q), p = s.project, list = joinTargets(currentAuto(s).steps, r.id), d = list.find((q) => q.id === r.drive)
  const set = (fn: (q: RejoinStep) => void, key = '') => editStep<RejoinStep>(r.id, fn, key), missed = d ? missedEvents(r, d) : []
  return <>
    <button className="primary" disabled={!list.length} onClick={() => pickRejoin(r.id)}><Icon n="join" />Pick the spot on the map</button>
    <Select label="Path to join" value={d?.id ?? ''} options={[...(d ? [] : [['', 'Pick one'] as [string, string]]), ...list.map((q) => [q.id, q.name] as [string, string])]} set={(v) => set((q) => { q.drive = v })} />
    {d && <label className="slider"><span>Where along it</span><input type="range" min={0} max={100} value={Math.round(r.at * 100)} onChange={(e) => set((q) => { q.at = +e.target.value / 100 }, 'join')} onPointerUp={endGroup} onBlur={endGroup} /><b>{Math.round(r.at * 100)}%</b></label>}
    {missed.length > 0 && <p className="hint">Joining here skips {missed.map((e) => p.actions.find((a) => a.id === e.action)?.name ?? 'an action').join(', ')}, which {missed.length > 1 ? 'happen' : 'happens'} earlier on that path. Rejoin sooner to include {missed.length > 1 ? 'them' : 'it'}.</p>}
    <p className="hint">You can also drag the yellow marker along the path. After joining, the robot does the rest of that path and every step after it.</p>
  </>
}

function Body({ step }: { step: Step }) {
  const p = useApp((s) => s.project)
  switch (step.type) {
    case 'drive': return <Drive d={step} />
    case 'rejoin': return <Rejoin r={step} />
    case 'action': { const set = (fn: (q: ActionStep) => void) => editStep<ActionStep>(step.id, fn)
      return <><div className="row"><Select label="Action" value={step.action} set={(v) => set((q) => { q.action = v; q.args = null })} options={[...(p.actions.some((a) => a.id === step.action) ? [] : [['', 'Pick one'] as [string, string]]), ...p.actions.map((a) => [a.id, a.name] as [string, string])]} /><button className="ghost" onClick={() => setUI({ dialog: 'actions' })}>Edit list</button></div>
        <Args params={p.actions.find((a) => a.id === step.action)?.fn?.params ?? []} value={step.args ?? p.actions.find((a) => a.id === step.action)?.args ?? []} set={(v) => set((q) => { q.args = v })} />
        <Toggle label="Wait for it to finish" on={step.wait} set={(v) => set((q) => { q.wait = v })} /><More><Num label="Give up after" unit="s" empty="never" value={step.timeout} min={0.05} set={(v) => set((q) => { q.timeout = v })} /></More></> }
    case 'wait': return <Num label="Wait for" unit="s" value={step.seconds} min={0} set={(v) => editStep<WaitStep>(step.id, (q) => { q.seconds = v! })} />
    case 'until': { const set = (fn: (q: UntilStep) => void) => editStep<UntilStep>(step.id, fn)
      return <><CheckEditor check={step.check} set={(c) => set((q) => { q.check = c! })} /><div className="grid2"><Num label="Give up after" unit="s" value={step.timeout} min={0.05} set={(v) => set((q) => { q.timeout = v! })} /><Num label="Preview as taking" unit="s" value={step.simSeconds} min={0} set={(v) => set((q) => { q.simSeconds = v! })} /></div></> }
    case 'if': { const set = (fn: (q: IfStep) => void) => editStep<IfStep>(step.id, fn)
      return <><CheckEditor allowFinish check={step.check} set={(c) => set((q) => { q.check = c! })} />{needsGuess(step.check) && <p className="hint">Only the real robot knows this answer. Use Preview as Yes or No in the flow to see each way.</p>}<p className="hint">To merge one side back in partway along a path, end that side with a Rejoin a path step.</p></> }
    case 'repeat': { const set = (fn: (q: RepeatStep) => void) => editStep<RepeatStep>(step.id, fn)
      return <><Num label="Up to" unit="times" value={step.times} min={1} max={30} step={1} dp={0} set={(v) => set((q) => { q.times = Math.round(v!) })} /><CheckEditor optional allowFinish check={step.check} set={(c) => set((q) => { q.check = c })} /></> }
    case 'together': { const set = (fn: (q: TogetherStep) => void) => editStep<TogetherStep>(step.id, fn)
      return <><Select label="Move on when" value={step.until} set={(v) => set((q) => { q.until = v })} options={[['all', 'Every lane is done'], ['first', 'The first lane is done']]} /><div className="btns"><button onClick={() => set((q) => { q.lanes.push([]) })}>Add a lane</button>{step.lanes.length > 2 && <button onClick={() => set((q) => { q.lanes.pop() })}>Remove the last lane</button>}</div></> }
    case 'call': return <>
      <Select label="Block" value={step.block} set={(v) => editStep<CallStep>(step.id, (q) => { q.block = v })} options={[...(p.autos.some((a) => a.id === step.block) ? [] : [['', 'Pick one'] as [string, string]]), ...p.autos.filter((a) => a.block).map((a) => [a.id, a.name] as [string, string])]} />
      <div className="btns">{p.autos.some((a) => a.id === step.block) && <button onClick={() => setUI({ autoId: step.block, step: null, point: null, time: 0 })}>Open this block</button>}<button onClick={() => { const id = addAuto('block'); edit((q) => { for (const a of q.autos) for (const x of allSteps(a.steps)) if (x.id === step.id && x.type === 'call') x.block = id }) }}>New empty block</button></div>
      <p className="hint">Change a block once and every auto that uses it changes too.</p></>
    case 'stop': return <p className="hint">The auto ends here and the robot holds still.</p>
  }
}
const TITLES = { rejoin: 'Rejoin a path', drive: 'Drive', action: 'Action', wait: 'Wait', until: 'Wait until', if: 'Decision', repeat: 'Repeat', together: 'At the same time', call: 'My block', stop: 'Stop' }

export function Inspector() {
  const s = useApp((q) => q), auto = currentAuto(s), p = s.project
  const step = s.ui.step ? stepIn(p, s.ui.step) : undefined
  const shape = p.field.shapes.find((z) => z.id === s.ui.shape)
  if (shape) {
    const set = (fn: (z: FieldShape) => void) => edit((q) => fn(q.field.shapes.find((z) => z.id === shape.id)!))
    return <div className="inspector stack"><h3>Field shape<span /><button className="icon" title="Delete" onClick={() => { edit((q) => { q.field.shapes = q.field.shapes.filter((z) => z.id !== shape.id) }); setUI({ shape: null }) }}><Icon n="trash" /></button></h3>
      <Text label="Name" value={shape.name} set={(v) => set((z) => { z.name = v })} />
      <Select label="What it does" value={shape.kind} set={(v) => set((z) => { z.kind = v })} options={[['wall', 'Wall: robot cannot go through'], ['slow', 'Slow area: speed limit'], ['mark', 'Just a drawing']]} />
      {shape.kind === 'slow' && <Num label="Speed limit" unit="m/s" value={shape.speed ?? 1.5} min={0.1} set={(v) => set((z) => { z.speed = v! })} />}
      <Select label="Color" value={shape.side} set={(v) => set((z) => { z.side = v })} options={[['blue', 'Blue'], ['red', 'Red'], ['none', 'Neutral']]} />
      <div className="grid2"><Num label="Center X" unit="m" dp={3} value={shape.x} set={(v) => set((z) => { z.x = v! })} /><Num label="Center Y" unit="m" dp={3} value={shape.y} set={(v) => set((z) => { z.y = v! })} /><Num label="Width" unit="m" dp={3} min={0.01} value={shape.w} set={(v) => set((z) => { z.w = v! })} /><Num label="Height" unit="m" dp={3} min={0.01} value={shape.h} set={(v) => set((z) => { z.h = v! })} /></div>
      <button onClick={() => edit((q) => { q.field.shapes.push({ ...shape, id: uid(), side: shape.side === 'blue' ? 'red' : shape.side === 'red' ? 'blue' : 'none', x: q.field.length - shape.x, y: q.field.symmetry === 'rotate' ? q.field.width - shape.y : shape.y }) })}>Copy to the other alliance side</button>
    </div>
  }
  if (!step) {
    const set = (fn: (q: Pose) => void) => edit((q) => fn(autoIn(q).start))
    return <div className="inspector stack"><h3>Start position</h3><div className="grid3"><Num label="X" unit="m" dp={3} step={0.05} value={auto.start.x} set={(v) => set((q) => { q.x = v! })} /><Num label="Y" unit="m" dp={3} step={0.05} value={auto.start.y} set={(v) => set((q) => { q.y = v! })} /><Num label="Facing" unit="°" scale={DEG} step={15} dp={1} value={auto.start.h} set={(v) => set((q) => { q.h = v! })} /></div>
      <p className="hint">Plan as the blue alliance. The robot flips everything by itself when you are red.</p></div>
  }
  const slot = findSlot(auto, step.id)!, len = listAt(auto, slot)?.length ?? 0
  return <div className="inspector stack" key={step.id}><h3>{TITLES[step.type]}<span />
    <button className="icon" title="Move up" disabled={slot.index === 0} onClick={() => moveStep(step.id, { ...slot, index: slot.index - 1 })}><Icon n="up" /></button>
    <button className="icon" title="Move down" disabled={slot.index >= len - 1} onClick={() => moveStep(step.id, { ...slot, index: slot.index + 2 })}><Icon n="down" /></button>
    {step.type !== 'call' && <button className="icon" title="Turn into a reusable block" onClick={() => makeBlock([step.id])}><Icon n="block" /></button>}
    <button className="icon" title="Duplicate" onClick={() => duplicateStep(step.id)}><Icon n="copy" /></button>
    <button className="icon" title="Delete" onClick={() => deleteStep(step.id)}><Icon n="trash" /></button></h3>
    <Body step={step} /></div>
}
