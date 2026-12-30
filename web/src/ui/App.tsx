import { useDeferredValue, useEffect, useMemo, useRef, useState } from 'react'
import { findProblems, type Problem } from '../core/checks.ts'
import { optimizeAuto } from '../core/optimize.ts'
import type { DriveStep } from '../core/types.ts'
import { download } from '../robot.ts'
import { addAuto, autoIn, currentAuto, deleteAuto, deleteStep, duplicateStep, edit, editStep, getGhosts, getRoutes, getState, readProject, redo, replaceProject, say, setUI, stepIn, undo, useApp, type Tool } from '../store.ts'
import { Icon, useEscape } from './bits.tsx'
import { Actions, ExportDialog, FieldDialog, Help, ImportDialog, RobotDialog } from './Dialogs.tsx'
import { describeGap, worstConflicts } from '../core/conflicts.ts'
import { MyRobot } from './MyRobot.tsx'
import { Robots } from './Robots.tsx'
import { FieldCanvas, fitView } from './FieldCanvas.tsx'
import { FlowPanel } from './FlowPanel.tsx'
import { goAround, Inspector } from './Inspector.tsx'
import { Timeline, togglePlay } from './Timeline.tsx'

const TOOLS: [Tool, string, string, string][] = [['select', 'cursor', 'Select and move', 'V'], ['drive', 'drive', 'Drive here', 'D'], ['action', 'bolt', 'Action on a path', 'A'], ['wall', 'wall', 'Edit walls', 'W']]
const saveFile = () => { const p = getState().project; download(`${p.name.replace(/[^\w -]/g, '') || 'autos'}.json`, JSON.stringify(p, null, 1)) }
const openFile = () => { const i = document.createElement('input'); i.type = 'file'; i.accept = '.json'; i.onchange = async () => { try { const f = i.files?.[0]; if (f) replaceProject(readProject(await f.text())) } catch (e) { say((e as Error).message) } }; i.click() }
const fasterAll = () => {
  const st = getState(), r = optimizeAuto(st.project, currentAuto(st))
  edit((p) => { autoIn(p).steps = r.auto.steps })
  say(r.blocked.length ? `${r.blocked.length} drive${r.blocked.length > 1 ? 's' : ''} still touch${r.blocked.length > 1 ? '' : 'es'} a wall. Check the red parts of the path.` : r.saved > 0.01 ? `Saved ${r.saved.toFixed(2)} s across this auto.` : 'This auto is already as fast as it gets for these points.')
}

function Menu({ label, items }: { label: React.ReactNode; items: [string, () => void, boolean?][] }) {
  const [open, setOpen] = useState(false)
  useEscape(open, () => setOpen(false))
  return <div className="menu"><button onClick={() => setOpen(!open)} aria-expanded={open}>{label}</button>{open && <><div className="scrim" onClick={() => setOpen(false)} /><div className="drop" role="menu">{items.map(([l, f, off]) => <button key={l} role="menuitem" disabled={off} onClick={() => { setOpen(false); f() }}>{l}</button>)}</div></>}</div>
}

function Problems() {
  const s = useApp((q) => q), project = useDeferredValue(s.project), id = s.ui.autoId, [open, setOpen] = useState(false)
  const list = useMemo(() => { const st = getState(); return findProblems(project, project.autos.find((a) => a.id === id) ?? project.autos[0], getRoutes(st)).concat(worstConflicts(project, currentAuto(st), getRoutes(st), getGhosts(st)).map((c): Problem => ({ level: 'warn', text: c.gap < 0.075 ? `You and "${c.name}" run into each other ${c.t.toFixed(1)} s in.` : `You and "${c.name}" use the same spot ${describeGap(c.gap)}.`, time: c.t, choices: c.choices }))) }, [project, id])
  const fix = (p: Problem) => { if (p.fix === 'around' && p.stepId) { const d = stepIn(getState().project, p.stepId); if (d) goAround(d as DriveStep) } else if (p.fix === 'faster') fasterAll() }
  const bad = list.some((p) => p.level === 'error')
  return <div className={`problems ${list.length ? (bad ? 'bad' : 'warn') : 'good'}`}>
    <button onClick={() => setOpen(!open)} aria-expanded={open}>{list.length ? `${list.length} thing${list.length > 1 ? 's' : ''} to check` : 'Ready to run'}</button>
    {open && list.length > 0 && <ul>{list.map((p, i) => <li key={i} className={p.level}><button onClick={() => { if (p.stepId) setUI({ step: p.stepId, point: null, shape: null }); if (p.choices) setUI({ guesses: new Map(p.choices), time: p.time, playing: false, robots: true, live: false }) }}>{p.text}</button>{p.fix && <button className="fix" onClick={() => fix(p)}>{p.fix === 'around' ? 'Go around' : 'Make it faster'}</button>}</li>)}</ul>}
  </div>
}

export function App() {
  const s = useApp((q) => q), { project: p, ui } = s, auto = currentAuto(s), rename = useRef<HTMLInputElement>(null)
  const [name, setName] = useState(auto.name)
  useEffect(() => setName(auto.name), [auto.name, auto.id])
  useEffect(() => {
    const key = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement, typing = /^(INPUT|TEXTAREA|SELECT)$/.test(t.tagName) && (t as HTMLInputElement).type !== 'checkbox', st = getState(), mod = e.metaKey || e.ctrlKey, k = e.key.toLowerCase()
      if (mod && k === 's') { e.preventDefault(); saveFile(); return }
      if (typing || st.ui.dialog) return
      if (mod && k === 'z') { e.preventDefault(); if (e.shiftKey) redo(); else undo(); return }
      if (mod && k === 'y') { e.preventDefault(); redo(); return }
      if (mod && k === 'd') { e.preventDefault(); if (st.ui.step) duplicateStep(st.ui.step); return }
      if (mod) return
      const tool = TOOLS.find((q) => q[3].toLowerCase() === k)
      if (tool) setUI({ tool: tool[0], pick: null })
      else if (e.key === ' ' && t.tagName !== 'BUTTON') { e.preventDefault(); togglePlay() } else if (e.key === 'Escape' && st.ui.pick) setUI({ pick: null }); else if (e.key === 'Escape') setUI({ pick: null, tool: 'select', step: null, point: null, shape: null })
      else if (e.key === 'Delete' || e.key === 'Backspace') {
        if (st.ui.shape) { const id = st.ui.shape; edit((q) => { q.field.shapes = q.field.shapes.filter((z) => z.id !== id) }); setUI({ shape: null }) } else if (st.ui.step && st.ui.point && (stepIn(st.project, st.ui.step) as DriveStep).points.length > 1) { const pt = st.ui.point; editStep<DriveStep>(st.ui.step, (d) => { d.points = d.points.filter((q) => q.id !== pt) }); setUI({ point: null }) } else if (st.ui.step) deleteStep(st.ui.step)
      }
    }
    addEventListener('keydown', key); return () => removeEventListener('keydown', key)
  }, [])
  useEffect(() => { if (!ui.note) return; const t = setTimeout(() => setUI({ note: null }), 5000); return () => clearTimeout(t) }, [ui.note])
  const autos = p.autos.filter((a) => !a.block), blocks = p.autos.filter((a) => a.block)
  const tip = ui.pick?.label ?? (ui.tool === 'drive' ? 'Click to drive there. Drag to set which way it faces. Shift-click continues the same drive.' : ui.tool === 'action' ? 'Click a path to run an action at that spot.' : ui.tool === 'wall' ? 'Drag to draw a wall. Click a shape to edit it.' : null)
  return <div className="app">
    <header className="top">
      <strong className="brand">StealthyPlot</strong>
      <Menu label="File" items={[['Open file', openFile], ['Import from another planner', () => setUI({ dialog: 'import' })], ['Save file', saveFile], ['Send to robot', () => setUI({ dialog: 'export' })]]} />
      <button onClick={() => setUI({ dialog: 'robot' })}>Robot</button><button onClick={() => setUI({ dialog: 'field' })}>Field</button><button onClick={() => setUI({ dialog: 'actions' })}>Actions</button>
      <div className="autopick"><select aria-label="Auto" value={auto.id} onChange={(e) => setUI({ autoId: e.target.value, step: null, point: null, time: 0, playing: false, guesses: new Map() })}>
        <optgroup label="Autos">{autos.map((a) => <option key={a.id} value={a.id}>{a.name}</option>)}</optgroup>{blocks.length > 0 && <optgroup label="My blocks">{blocks.map((a) => <option key={a.id} value={a.id}>{a.name}</option>)}</optgroup>}</select>
        <Menu label={<Icon n="plus" />} items={[['New auto', () => addAuto('blank')], ['Copy this one', () => addAuto('copy')], ['Flip this one left to right', () => addAuto('flip')], ['New reusable block', () => addAuto('block')], [`Delete "${auto.name}"`, deleteAuto, !auto.block && autos.length < 2]]} /></div>
      <span className="grow" />
      <button className="icon" title="Undo" disabled={!s.undo.length} onClick={undo}><Icon n="undo" /></button><button className="icon" title="Redo" disabled={!s.redo.length} onClick={redo}><Icon n="redo" /></button><button className="icon" title="How it works" onClick={() => setUI({ dialog: 'help' })}><Icon n="help" /></button>
      <button className="primary" onClick={() => setUI({ dialog: 'export' })}><Icon n="send" />Send to robot</button>
    </header>
    <main>
      <div className="stage"><FieldCanvas />
        <div className="tools" role="toolbar" aria-label="Map tools">{TOOLS.map(([t, i, l, k]) => <button key={t} className={ui.tool === t ? 'on' : ''} title={`${l} (${k})`} aria-label={l} aria-pressed={ui.tool === t} onClick={() => setUI({ tool: t, pick: null })}><Icon n={i} s={18} /><kbd>{k}</kbd></button>)}<hr /><button title="Fit the field" aria-label="Fit the field" onClick={fitView}><Icon n="fit" s={18} /></button></div>
        <div className="views">{([['speed', 'Speed colors'], ['routes', 'Other routes'], ['tags', 'Tags'], ['cameras', 'Cameras']] as const).map(([k, l]) => <button key={k} className={ui.show[k] ? 'on' : ''} aria-pressed={ui.show[k]} onClick={() => setUI({ show: { ...ui.show, [k]: !ui.show[k] } })}>{l}</button>)}<button className={ui.robots ? 'on' : ''} aria-expanded={ui.robots} onClick={() => setUI({ robots: !ui.robots, live: false })}><Icon n="robot" s={14} />Other robots{p.others.length > 0 && ` (${p.others.length})`}</button><button className={ui.live ? 'on' : ''} aria-expanded={ui.live} onClick={() => setUI({ live: !ui.live, robots: false })}><i className={`lamp ${ui.link?.phase ?? ''}`} />My robot</button></div>
        {ui.robots && <Robots />}{ui.live && <MyRobot />}
        {tip && <div className="tip">{tip}{ui.pick && <button onClick={() => setUI({ pick: null })}>{ui.pick.more ? 'Done' : 'Cancel'}</button>}</div>}
        {ui.show.speed && <div className="legend"><span>Slow</span><i /><span>{(p.robot.topSpeed * p.robot.effort).toFixed(1)} m/s</span></div>}
        {ui.note && <div className="note" role="status">{ui.note}</div>}
      </div>
      <aside><div className="panelhead"><input ref={rename} aria-label="Auto name" value={name} onChange={(e) => setName(e.target.value)} onBlur={() => { const n = name.trim(); if (n && n !== auto.name && !p.autos.some((a) => a.name === n)) edit((q) => { autoIn(q).name = n }); else setName(auto.name) }} onKeyDown={(e) => { if (e.key === 'Enter') rename.current?.blur() }} />{auto.block && <em>block</em>}<button onClick={fasterAll} title="Reshape every drive for the shortest time"><Icon n="fast" />Make it all faster</button></div>
        <Problems /><FlowPanel auto={auto} /><Inspector /></aside>
    </main>
    <Timeline />
    {ui.dialog === 'robot' && <RobotDialog />}{ui.dialog === 'field' && <FieldDialog />}{ui.dialog === 'actions' && <Actions />}{ui.dialog === 'export' && <ExportDialog />}{(ui.dialog === 'import' || ui.dialog === 'import-other') && <ImportDialog key={ui.dialog} as={ui.dialog === 'import' ? 'mine' : 'other'} />}{ui.dialog === 'help' && <Help />}
  </div>
}
