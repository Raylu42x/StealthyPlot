import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { allSteps, DRIVE_COLOR, needsGuess } from '../core/flow.ts'
import { routeAround } from '../core/optimize.ts'
import type { Auto, DriveStep, RejoinStep, Step, StepType } from '../core/types.ts'
import { currentAuto, editStep, getRun, insertStep, linkOf, makeStep, moveStep, newPoint, setUI, pickRejoin, startOf, targetsAt, useApp, type Slot } from '../store.ts'
import { describeCheck, Icon, useEscape } from './bits.tsx'

const KINDS: [StepType, string, string, string][] = [
  ['drive', 'drive', 'Drive', 'Click the map to pick where'], ['action', 'bolt', 'Do an action', 'Shoot, intake, spin a motor'],
  ['call', 'block', 'My block', 'Reuse steps you grouped'], ['if', 'fork', 'Decision', 'Go one way or the other'], ['rejoin', 'join', 'Rejoin a path', 'Merge into another path where you pick'],
  ['wait', 'clock', 'Wait', 'A set time'],
  ['until', 'eye', 'Wait until', 'Until something is true'], ['repeat', 'loop', 'Repeat', 'Run steps more than once'],
  ['together', 'lanes', 'At the same time', 'Run two lists side by side'], ['stop', 'stop', 'Stop here', 'End the auto early'],
]
export function AddMenu({ slot, anchor, close }: { slot: Slot; anchor: HTMLElement; close: () => void }) {
  const box = useRef<HTMLDivElement>(null)
  // Beside the button that opened it, but always fully on screen
  useLayoutEffect(() => {
    const m = box.current!, b = anchor.getBoundingClientRect(), w = m.offsetWidth, h = m.offsetHeight
    m.style.left = `${Math.max(8, Math.min(innerWidth - w - 8, b.left + b.width / 2 - w / 2))}px`
    m.style.top = `${Math.max(8, Math.min(innerHeight - h - 8, b.bottom + 4))}px`
    m.querySelector('button')?.focus()
  }, [anchor])
  const p = useApp((s) => s.project)
  useEscape(true, close)
  const targets = targetsAt(slot)
  const add = (t: StepType) => {
    const step = makeStep(t, p)
    if (t === 'rejoin') { (step as RejoinStep).drive = targets[0].id; insertStep(step, slot); close(); pickRejoin(step.id); return }
    insertStep(step, slot); close()
    if (t === 'drive') setUI({ pick: { kind: 'point', label: 'Click where the robot should go', done: (a) => {
      const from = startOf(step.id), via = from ? routeAround(from, a, p.robot, p.field) ?? [] : [], end = newPoint(a, null, 0)
      editStep<DriveStep>(step.id, (d) => { d.points = [...via.map((v) => newPoint(v)), end] }); setUI({ step: step.id, point: end.id })
    } } })
  }
  return createPortal(<><div className="scrim" onClick={close} /><div className="addmenu" role="menu" ref={box}>
    {KINDS.map(([t, i, l, d]) => <button key={t} role="menuitem" disabled={t === 'rejoin' && !targets.length} onClick={() => add(t)}><Icon n={i} /><span><b>{l}</b><small>{t === 'rejoin' && !targets.length ? 'Needs a drive on another side, or later on' : d}</small></span></button>)}
  </div></>, document.body)
}

function Gap({ slot }: { slot: Slot }) {
  const [open, setOpen] = useState<HTMLElement | null>(null), [over, setOver] = useState(false)
  return <div className={`gap ${over ? 'over' : ''} ${open ? 'open' : ''}`} onDragOver={(e) => { e.preventDefault(); setOver(true) }} onDragLeave={() => setOver(false)}
    onDrop={(e) => { e.preventDefault(); e.stopPropagation(); setOver(false); moveStep(e.dataTransfer.getData('text/step'), slot) }}>
    <button aria-label="Add a step here" onClick={(e) => setOpen(e.currentTarget)}><Icon n="plus" s={12} /></button>
    {open && <AddMenu slot={slot} anchor={open} close={() => setOpen(null)} />}
  </div>
}

function List({ steps, parent, lane, taken }: { steps: Step[]; parent: string | null; lane: number; taken: boolean }) {
  return <div className="list"><Gap slot={{ parent, lane, index: 0 }} />
    {steps.map((s, i) => <div key={s.id} className="item"><Card step={s} taken={taken} /><Gap slot={{ parent, lane, index: i + 1 }} /></div>)}
    {!steps.length && parent && <span className="none">Nothing</span>}
  </div>
}

function Card({ step, taken: usual }: { step: Step; taken: boolean }) {
  const s = useApp((q) => q), p = s.project, run = getRun(s), taken = run.joined.size ? run.starts.has(step.id) || run.joined.has(step.id) : usual, on = s.ui.step === step.id
  const el = useRef<HTMLDivElement>(null)
  useEffect(() => { if (on) el.current?.scrollIntoView({ block: 'nearest' }) }, [on])
  const spans = run.spans.filter((q) => (step.type === 'call' ? q.owner === step.id && q.track === 0 : q.stepId === step.id) && (q.kind !== 'action' || step.type === 'action' || step.type === 'call'))
  const live = spans.some((q) => s.ui.time >= q.t0 && s.ui.time < q.t1) && s.ui.time > 0
  const secs = spans[0] ? `${((step.type === 'call' ? spans[spans.length - 1].t1 : spans[0].t1) - spans[0].t0).toFixed(2)} s` : ''
  let icon = 'plus', title = '', sub = '', color = '#8796a1'
  if (step.type === 'drive') {
    icon = 'drive'; color = DRIVE_COLOR; title = step.name
    const bits = [step.events.length && `${step.events.length} action${step.events.length > 1 ? 's' : ''} on the way`, step.aim && 'aiming', step.points.length > 1 && `${step.points.length - 1} waypoint${step.points.length > 2 ? 's' : ''}`, step.endSpeed > 0 ? 'keeps moving' : (linkOf(step.id)?.speed ?? 0) > 0 && 'flows into the next drive'].filter(Boolean)
    sub = step.points.length ? bits.join(', ') : 'Click the map to set where'
  } else if (step.type === 'rejoin') {
    icon = 'join'; color = '#ffd84d'; title = 'Rejoin'
    const d = allSteps(currentAuto(s).steps).find((q) => q.id === step.drive)
    sub = d?.type === 'drive' ? `${d.name}, ${Math.round(step.at * 100)}% along` : 'Pick a path to join'
  } else if (step.type === 'action') { const a = p.actions.find((q) => q.id === step.action); icon = 'bolt'; color = a?.color ?? '#ff5c5c'; title = a?.name ?? 'Pick an action'; const args = step.args ?? a?.args ?? []; sub = [a?.fn?.params.map((q, i) => `${q.name} ${args[i] ?? ''}`).join(', '), step.wait ? '' : 'in the background'].filter(Boolean).join(', ') } else if (step.type === 'call') { icon = 'block'; color = '#7ee2a8'; title = p.autos.find((q) => q.id === step.block)?.name ?? 'Pick a block' } else if (step.type === 'wait') { icon = 'clock'; title = 'Wait' } else if (step.type === 'until') { icon = 'eye'; title = 'Wait until'; sub = describeCheck(p, step.check) } else if (step.type === 'if') { icon = 'fork'; color = '#ff9f45'; title = describeCheck(p, step.check) } else if (step.type === 'repeat') { icon = 'loop'; color = '#b18cff'; title = `Repeat ${step.times} times`; sub = step.check ? `while: ${describeCheck(p, step.check)}` : '' } else if (step.type === 'together') { icon = 'lanes'; color = '#3ac9c4'; title = 'At the same time'; sub = step.until === 'all' ? 'until all finish' : 'until the first finishes' } else { icon = 'stop'; color = '#ff5c5c'; title = 'Stop here' }
  const result = run.decisions.find((d) => d.stepId === step.id)?.result
  const lane = (label: string, steps: Step[], i: number, active: boolean, cls = '') => <div className={`lane ${cls} ${active ? 'active' : run.joined.size && allSteps(steps).some((q) => run.starts.has(q.id) || run.joined.has(q.id)) ? 'via' : ''}`}><h4>{label}</h4><List steps={steps} parent={step.id} lane={i} taken={taken && active} /></div>
  return <div className={`node ${taken ? '' : 'off'}`}>
    <div ref={el} className={`card ${on ? 'on' : ''} ${live ? 'live' : ''} ${step.type}`} style={{ ['--c' as string]: color }} draggable role="button" tabIndex={0} aria-pressed={on}
      onDragStart={(e) => { e.dataTransfer.setData('text/step', step.id); e.dataTransfer.effectAllowed = 'move' }}
      onClick={() => setUI({ step: step.id, point: null, shape: null })} onKeyDown={(e) => { if (e.key === 'Enter') setUI({ step: step.id, point: null, shape: null }) }}>
      <i className="ico"><Icon n={icon} s={15} /></i><div><b>{title}</b>{sub && <small>{sub}</small>}</div><time>{secs}</time>
    </div>
    {step.type === 'if' && <>
      {needsGuess(step.check) && <div className="guess" role="group" aria-label="Answer to preview"><span>Preview as</span>
        {[true, false].map((v) => <button key={String(v)} className={result === v ? 'on' : ''} onClick={() => setUI({ guesses: new Map(s.ui.guesses).set(step.id, v) })}>{v ? 'Yes' : 'No'}</button>)}</div>}
      <div className="lanes">{lane('Yes', step.yes, 0, result !== false, 'yes')}{lane('No', step.no, 1, result === false, 'no')}</div></>}
    {step.type === 'repeat' && <div className="lanes one">{lane('Each time', step.steps, 0, true, 'rep')}</div>}
    {step.type === 'together' && <div className="lanes">{step.lanes.map((l, i) => <div key={i} style={{ display: 'contents' }}>{lane(`Lane ${i + 1}`, l, i, true, 'tog')}</div>)}</div>}
  </div>
}

export function FlowPanel({ auto }: { auto: Auto }) {
  const s = useApp((q) => q)
  const [open, setOpen] = useState<HTMLElement | null>(null)
  const none = !s.ui.step && !s.ui.shape
  return <div className="flow" onClick={(e) => { if (e.target === e.currentTarget) setUI({ step: null, point: null }) }}>
    <button className={`startcard ${none ? 'on' : ''}`} onClick={() => setUI({ step: null, point: null, shape: null })}><Icon n="pin" s={15} /><b>Start</b><small>{auto.start.x.toFixed(2)}, {auto.start.y.toFixed(2)} m, {Math.round((auto.start.h * 180) / Math.PI)}°</small></button>
    {auto.steps.length ? <List steps={auto.steps} parent={null} lane={0} taken /> : <div className="empty">
      <h3>Build your first auto</h3>
      <ol><li>Drag the green robot to where you start.</li><li>Click <b>Drive here</b>, then click the map.</li><li>Add an action, like shooting.</li><li>Press play.</li></ol>
      <button className="primary" onClick={() => setUI({ tool: 'drive' })}><Icon n="drive" />Drive here</button>
    </div>}
    <div className="addrow"><button onClick={(e) => setOpen(e.currentTarget)}><Icon n="plus" />Add a step</button>{open && <AddMenu slot={{ parent: null, lane: 0, index: currentAuto(s).steps.length }} anchor={open} close={() => setOpen(null)} />}</div>
  </div>
}
