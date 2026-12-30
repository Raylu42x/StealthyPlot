import { useEffect, useState, type ReactNode } from 'react'
import { setupSnippet } from '../core/codegen.ts'
import { importWpilibField, rebuiltField } from '../core/field.ts'
import { allSteps } from '../core/flow.ts'
import { limits, motorAccel } from '../core/path.ts'
import type { Found } from '../core/scan.ts'
import { uid, type Action, type Condition, type FunctionRef } from '../core/types.ts'
import { buildFiles, canLink, connect, download, getLink, readLinkedProject, rememberedFolder, scanLinked, send, zip } from '../robot.ts'
import { edit, getState, importFiles, type ImportResult, readProject, replaceProject, say, setUI, useApp } from '../store.ts'
import { Args, DEG, Icon, More, Num, Select, Text, Toggle, useEscape } from './bits.tsx'

const COLORS = ['#f5a524', '#4cc38a', '#b18cff', '#ff7ad9', '#3ac9c4', '#ff7a5c', '#c8d44a', '#7aa7ff']
function Frame({ title, children, wide }: { title: string; children: ReactNode; wide?: boolean }) {
  const close = () => setUI({ dialog: null })
  useEscape(true, close)
  return <div className="backdrop" onPointerDown={(e) => e.target === e.currentTarget && close()}><div className={`dialog ${wide ? 'wide' : ''}`} role="dialog" aria-modal="true" aria-label={title}><header><h2>{title}</h2><button className="icon" aria-label="Close" onClick={close}><Icon n="x" /></button></header><div className="body stack">{children}</div></div></div>
}
const oops = (e: unknown) => { if ((e as DOMException)?.name !== 'AbortError') say((e as Error).message ?? String(e)) }

/** Folder row shared by the blocks and send screens. */
function Folder({ after }: { after?: () => void }) {
  const [old, setOld] = useState<FileSystemDirectoryHandle | null>(null), link = getLink(), [, bump] = useState(0)
  useEffect(() => { void rememberedFolder().then(setOld) }, [])
  const go = async (h?: FileSystemDirectoryHandle) => { try { await connect(h); bump((n) => n + 1); after?.() } catch (e) { oops(e) } }
  if (!canLink()) return <p className="hint">This browser can't open folders. Use Chrome, Edge, or another Chromium browser to connect your robot project, or download the files as a zip.</p>
  return <div className="folder"><Icon n="folder" /><div><b>{link ? link.name : 'No robot project connected'}</b><small>{link ? 'Connected' : 'Pick the folder that has build.gradle in it'}</small></div>
    {!link && old && <button className="primary" onClick={() => go(old)}>Reconnect {old.name}</button>}<button className={!link && !old ? 'primary' : ''} onClick={() => go()}>{link ? 'Change' : 'Pick folder'}</button></div>
}

const fnText = (f?: FunctionRef) => (f ? `${f.call.replace('functions.', '')}(${f.params.map((q) => `${q.java} ${q.name}`).join(', ')})` : '')
export function Actions() {
  const p = useApp((s) => s.project)
  const [sel, setSel] = useState<string | null>(p.actions[0]?.id ?? p.conditions[0]?.id ?? null), [found, setFound] = useState<Found[] | null>(null)
  const scan = () => { if (getLink()) scanLinked(getState().project).then(setFound, oops) }
  // Coming back from VS Code refreshes the list by itself.
  useEffect(() => { scan(); addEventListener('focus', scan); return () => removeEventListener('focus', scan) }, [])
  const a = p.actions.find((q) => q.id === sel), c = p.conditions.find((q) => q.id === sel)
  const setA = (fn: (q: Action) => void) => edit((q) => fn(q.actions.find((x) => x.id === sel)!))
  const setC = (fn: (q: Condition) => void) => edit((q) => fn(q.conditions.find((x) => x.id === sel)!))
  const unique = (n: string) => { const all = [...p.actions, ...p.conditions].map((q) => q.name); let r = n, i = 2; while (all.includes(r)) r = `${n} ${i++}`; return r }
  const color = COLORS[p.actions.length % COLORS.length]
  const ident = (n: string) => { const w = n.replace(/[^A-Za-z0-9 ]/g, '').trim().split(/\s+/); const r = w.map((x, i) => (i ? x[0].toUpperCase() + x.slice(1) : x[0]?.toLowerCase() + x.slice(1))).join(''); return /^[A-Za-z]/.test(r) ? r : 'myFunction' }
  const addA = (q: Partial<Action>) => { const n: Action = { id: uid(), name: unique(q.name ?? 'New action'), color, kind: 'function', seconds: 1, ...q } as Action; n.name = unique(q.name ?? 'New action'); edit((x) => { x.actions.push(n) }); setSel(n.id) }
  const addC = (q: Partial<Condition>) => { const n = { id: uid(), kind: 'function', ...q, name: unique(q.name ?? 'New check') } as Condition; edit((x) => { x.conditions.push(n) }); setSel(n.id) }
  const uses = (call: string) => [...p.actions, ...p.conditions].some((q) => q.fn?.call === call)
  const news = found?.filter((f) => !uses(f.ref.call)) ?? []
  const lost = (f?: FunctionRef) => found && f && !found.some((q) => q.ref.call === f.call)
  const adopt = (f: Found) => (f.ref.returns === 'boolean' ? (f.ref.params.length ? say('Checks cannot have inputs yet.') : addC({ name: f.name, fn: f.ref })) : addA({ name: f.name, fn: f.ref, args: f.args }))
  const usedBy = (id: string) => p.autos.flatMap((x) => allSteps(x.steps)).some((s) => (s.type === 'action' && s.action === id) || (s.type === 'drive' && s.events.some((e) => e.action === id)) || ('check' in s && s.check?.kind === 'condition' && s.check.id === id))
  const remove = () => { if (usedBy(sel!)) { say('This is still used in an auto. Remove it there first.'); return } edit((q) => { q.actions = q.actions.filter((x) => x.id !== sel); q.conditions = q.conditions.filter((x) => x.id !== sel) }); setSel(null) }
  return <Frame title="Actions and checks" wide>
    <Folder after={scan} />
    <div className="split"><nav>
      <h4>Actions<span /></h4>
      {p.actions.map((q) => <button key={q.id} className={sel === q.id ? 'on' : ''} onClick={() => setSel(q.id)}><i style={{ background: q.color }} />{q.name}{lost(q.fn) && <small>not in code yet</small>}</button>)}
      <h4>Checks for decisions<span /></h4>
      {p.conditions.map((q) => <button key={q.id} className={sel === q.id ? 'on' : ''} onClick={() => setSel(q.id)}><i className="q">?</i>{q.name}{lost(q.fn) && <small>not in code yet</small>}</button>)}
      {found && <><h4>Found in your code<span /><button className="icon" title="Look again" onClick={scan}><Icon n="refresh" /></button></h4>
        {news.map((f) => <button key={f.ref.call} title={f.about || f.where} onClick={() => adopt(f)}><Icon n="plus" s={13} />{f.name}<small>{f.where}</small></button>)}{!news.length && <p className="hint">Everything found is already a block.</p>}</>}
      <h4>New<span /></h4>
      <button onClick={() => addA({ name: 'New action', fn: { call: 'functions.newAction', returns: 'command', params: [] }, args: [] })}><Icon n="code" s={13} />Function</button>
      <button onClick={() => addC({ name: 'New check', fn: { call: 'functions.newCheck', returns: 'boolean', params: [] } })}><Icon n="eye" s={13} />Yes/No function</button>
      <button onClick={() => addA({ name: 'Spin a motor', kind: 'motor', motor: { canId: 20, mode: 'percent', value: 50, stopAtEnd: true } })}><Icon n="loop" s={13} />Spin a motor</button>
      <button onClick={() => addC({ name: 'Sensor', kind: 'dio', dio: { channel: 0, inverted: false } })}><Icon n="bolt" s={13} />Digital sensor</button>
      <button onClick={() => addA({ name: 'Pasted code', kind: 'code', code: { imports: '', start: '', loop: '', done: 'true', end: '' } })}><Icon n="copy" s={13} />Pasted Java</button>
    </nav><section className="stack">
      {a && <>
        <div className="row"><Text label="Name" value={a.name} set={(v) => { if (!v.trim()) return; const n = v === a.name ? v : unique(v.trim()); setA((q) => { if (q.fn?.call === `functions.${ident(q.name)}` && lost(q.fn) !== false) q.fn.call = `functions.${ident(n)}`; q.name = n }) }} /><label className="text color"><span>Color</span><input type="color" value={a.color} onChange={(e) => { const v = e.target.value; edit((q) => { q.actions.find((x) => x.id === a.id)!.color = v }, 'color') }} /></label></div>
        <Num label={a.kind === 'motor' && a.motor?.stopAtEnd ? 'Runs for' : 'Usually takes'} unit="s" value={a.seconds} min={0} set={(v) => setA((q) => { q.seconds = v! })} hint={a.kind === 'motor' ? 'When a drive holds it, it runs for as long as it is held.' : 'Used for the plan and preview. The robot waits for the real thing.'} />
        {a.kind === 'function' && a.fn && <>
          <p className="codeline"><code>{fnText(a.fn)}</code><small>{a.fn.call.startsWith('functions.') ? 'in AutoFunctions.java' : a.fn.call.replace(/\.\w+$/, '')}</small></p>
          <Args params={a.fn.params} value={a.args ?? []} set={(v) => setA((q) => { q.args = v })} />
          {a.fn.call.startsWith('functions.') && lost(a.fn) !== false && <><div className="btns"><button onClick={() => setA((q) => { q.fn!.params.push({ name: `value${q.fn!.params.length + 1}`, type: 'number', java: 'double' }); q.args = [...(q.args ?? []), 0] })}>Add a number input</button>{a.fn.params.length > 0 && <button onClick={() => setA((q) => { q.fn!.params.pop(); q.args?.pop() })}>Remove last input</button>}</div>
            {a.fn.params.map((x, i) => <Text key={i} label={`Input ${i + 1} name`} value={x.name} set={(v) => { if (/^[a-z]\w*$/.test(v)) setA((q) => { q.fn!.params[i].name = v }); else say('Input names start with a small letter and have no spaces.') }} />)}
            <p className="hint">Sending to the robot adds an empty <code>{a.fn.call.replace('functions.', '')}</code> function to AutoFunctions.java. Open it in VS Code and call the functions you already use in teleop.</p></>}
        </>}
        {a.kind === 'motor' && a.motor && <><div className="grid3"><Num label="CAN ID" value={a.motor.canId} min={0} max={62} step={1} dp={0} set={(v) => setA((q) => { q.motor!.canId = v! })} /><Select label="Run at" value={a.motor.mode} set={(v) => setA((q) => { q.motor!.mode = v })} options={[['percent', 'Power %'], ['rps', 'Speed (turns/s)']]} /><Num label="Amount" value={a.motor.value} step={5} min={a.motor.mode === 'percent' ? -100 : undefined} max={a.motor.mode === 'percent' ? 100 : undefined} set={(v) => setA((q) => { q.motor!.value = v! })} /></div>
          <Toggle label="Stop the motor when done" on={a.motor.stopAtEnd} set={(v) => setA((q) => { q.motor!.stopAtEnd = v })} /><p className="hint">For a TalonFX (Kraken or Falcon) that no subsystem uses yet. If a subsystem already owns the motor, call that subsystem's function instead.</p></>}
        {a.kind === 'code' && a.code && <><Text mono area={3} label="When it starts" value={a.code.start} set={(v) => setA((q) => { q.code!.start = v })} placeholder="robot.shooter.setSpeed(60);" /><Text mono area={3} label="Every 20 ms" value={a.code.loop} set={(v) => setA((q) => { q.code!.loop = v })} /><Text mono label="Done when" value={a.code.done} set={(v) => setA((q) => { q.code!.done = v })} placeholder="robot.shooter.atSpeed()" /><Text mono area={2} label="When it ends" value={a.code.end} set={(v) => setA((q) => { q.code!.end = v })} /><More title="Imports"><Text mono area={2} label="One per line" value={a.code.imports} set={(v) => setA((q) => { q.code!.imports = v })} /></More></>}
        <button className="danger" onClick={remove}><Icon n="trash" />Delete action</button></>}
      {c && <>
        <Text label="Name" value={c.name} set={(v) => { if (!v.trim()) return; const n = v === c.name ? v : unique(v.trim()); setC((q) => { if (q.fn?.call === `functions.${ident(q.name)}` && lost(q.fn) !== false) q.fn.call = `functions.${ident(n)}`; q.name = n }) }} />
        {c.kind === 'function' && <p className="codeline"><code>{fnText(c.fn)}</code><small>{c.fn?.call.startsWith('functions.') ? 'in AutoFunctions.java' : c.fn?.call.replace(/\.\w+$/, '')}</small></p>}
        {c.kind === 'dio' && c.dio && <><Num label="DIO port" value={c.dio.channel} min={0} max={25} step={1} dp={0} set={(v) => setC((q) => { q.dio!.channel = v! })} /><Toggle label="Reads backwards (common for beam breaks)" on={c.dio.inverted} set={(v) => setC((q) => { q.dio!.inverted = v })} /></>}
        {c.kind === 'code' && <Text mono label="True when" value={c.code ?? ''} set={(v) => setC((q) => { q.code = v })} />}
        <button className="danger" onClick={remove}><Icon n="trash" />Delete check</button></>}
      {!a && !c && <p className="hint">Pick something on the left. Actions are things the robot does. Checks answer yes or no, for decisions.</p>}
    </section></div>
  </Frame>
}

const cameraHints = {
  limelight: "Also set its position on the robot in the Limelight's own settings page.",
  photonvision: 'Needs the PhotonLib vendor library in your robot project. Calibrate the camera and load the field in PhotonVision.',
  custom: 'Your own code reads this one. Send to robot shows the lines to call.',
}
export function RobotDialog() {
  const p = useApp((s) => s.project), r = p.robot, l = limits(r), real = Math.min(l.accel, motorAccel(r, 0))
  const N = (label: string, key: 'mass' | 'moi' | 'length' | 'width' | 'wheelbase' | 'trackwidth' | 'wheelRadius' | 'gearing' | 'topSpeed' | 'stallTorque' | 'maxTorque' | 'grip', unit: string, hint = '', dp = 3) => <Num label={label} unit={unit} dp={dp} min={0.001} value={r[key]} hint={hint} set={(v) => edit((q) => { q.robot[key] = v! })} />
  return <Frame title="Robot">
    <h4>Size and weight</h4><div className="grid3">{N('Length with bumpers', 'length', 'm')}{N('Width with bumpers', 'width', 'm')}{N('Weight', 'mass', 'kg', 'With battery and bumpers', 1)}</div>
    <label className="slider"><span>How hard to drive</span><input type="range" min={40} max={100} value={Math.round(r.effort * 100)} onChange={(e) => { const v = +e.target.value / 100; edit((q) => { q.robot.effort = v }, 'effort') }} onPointerUp={() => {}} /><b>{Math.round(r.effort * 100)}%</b></label>
    <p className="hint">Plans use up to {l.top.toFixed(1)} m/s and {real.toFixed(1)} m/s². Start near 60% on a new robot and raise it as the driving proves itself. The rest is kept for corrections.</p>
    <More title="Drivetrain"><div className="grid3">{N('Speed at 12 V', 'topSpeed', 'm/s', 'kSpeedAt12Volts in TunerConstants')}{N('Drive gearing', 'gearing', ': 1', 'kDriveGearRatio')}{N('Wheel radius', 'wheelRadius', 'm', '', 4)}{N('Wheelbase', 'wheelbase', 'm', 'Front to back between wheels', 4)}{N('Trackwidth', 'trackwidth', 'm', 'Left to right between wheels', 4)}{N('Tire grip', 'grip', 'µ', 'About 1.0 to 1.3 on carpet')}{N('Motor stall torque', 'stallTorque', 'N·m', 'Kraken X60: 7.09')}{N('Torque at current limit', 'maxTorque', 'N·m', 'Kraken X60 at 120 A: about 2.3')}{N('Turning inertia', 'moi', 'kg·m²', 'From CAD, or about mass × 0.1')}</div></More>
    <More title="Cameras" open><p className="hint">These show where AprilTags are in view, and write the code that reads them. A name must match the camera's name on the robot network.</p>
      {r.cameras.map((c) => { const set = (fn: (x: typeof c) => void) => edit((q) => fn(q.robot.cameras.find((x) => x.id === c.id)!)); return <div key={c.id} className="sub"><div className="row"><Text label="Name" value={c.name} set={(v) => set((x) => { x.name = v })} /><Select label="Type" value={c.kind} set={(v) => set((x) => { x.kind = v })} options={[['limelight', 'Limelight'], ['photonvision', 'PhotonVision'], ['custom', 'Custom']]} /><button className="icon" title="Remove camera" onClick={() => edit((q) => { q.robot.cameras = q.robot.cameras.filter((x) => x.id !== c.id) })}><Icon n="trash" /></button></div><div className="grid3"><Num label="Forward" unit="m" value={c.x} set={(v) => set((x) => { x.x = v! })} /><Num label="Left" unit="m" value={c.y} set={(v) => set((x) => { x.y = v! })} /><Num label="Turned" unit="°" scale={DEG} step={15} dp={0} value={c.yaw} set={(v) => set((x) => { x.yaw = v! })} /><Num label="View angle" unit="°" scale={DEG} step={5} dp={0} min={10} max={170} value={c.fov} set={(v) => set((x) => { x.fov = v! })} /><Num label="Trust up to" unit="m" value={c.range} min={0.5} set={(v) => set((x) => { x.range = v! })} />{c.kind === 'photonvision' && <><Num label="Height" unit="m" value={c.z} min={0} set={(v) => set((x) => { x.z = v! })} hint="Floor to lens" /><Num label="Tilted up" unit="°" scale={DEG} step={5} dp={1} min={-90} max={90} value={c.pitch} set={(v) => set((x) => { x.pitch = v! })} /></>}</div><p className="hint">{cameraHints[c.kind]}</p></div> })}
      <button onClick={() => edit((q) => { q.robot.cameras.push({ id: uid(), name: `limelight-${q.robot.cameras.length + 1}`, kind: 'limelight', x: 0, y: 0, z: 0.5, yaw: Math.PI, pitch: 0, fov: 80 / DEG, range: 4.5 }) })}><Icon n="plus" />Add a camera</button></More>
    <More title="Following and tag tuning"><Tuning /></More>
    <More title="Code"><Text mono label="Package of RobotContainer" value={r.teamPackage} set={(v) => { if (/^[a-z][\w]*(\.[a-z]\w*)*$/.test(v)) edit((q) => { q.robot.teamPackage = v }); else say('A package looks like frc.robot') }} /><Select label="WPILib year" value={String(r.wpilibYear)} set={(v) => edit((q) => { q.robot.wpilibYear = +v as 2026 | 2027 })} options={[['2026', '2026 (roboRIO)'], ['2027', '2027 (SystemCore)']]} /><Toggle label="Swerve made with CTRE Tuner X" on={r.ctre} set={(v) => edit((q) => { q.robot.ctre = v })} hint="Lets the robot use its Pigeon and motors to notice when its wheels are spinning against something." /></More>
  </Frame>
}
function Tuning() {
  const t = useApp((s) => s.project.tuning), set = (k: keyof typeof t) => (v: number | null) => edit((q) => { q.tuning[k] = v! })
  return <><p className="hint">Only the real robot uses these. Raise the position strength until it holds the line, and lower it if the robot shakes.</p><div className="grid3">
    <Num label="Position strength" value={t.kPosition} min={0} step={0.5} set={set('kPosition')} /><Num label="Heading strength" value={t.kHeading} min={0} step={0.5} set={set('kHeading')} /><Num label="Look ahead" unit="s" value={t.lead} min={0} step={0.01} dp={3} set={set('lead')} hint="Covers the delay between a command and the wheels reacting." />
    <Num label="Close enough" unit="m" value={t.tolPosition} min={0.005} step={0.01} dp={3} set={set('tolPosition')} /><Num label="Angle close enough" unit="°" scale={DEG} value={t.tolHeading} min={0.2} step={0.5} dp={1} set={set('tolHeading')} />
    <Num label="Farthest tag to trust" unit="m" value={t.tagRange} min={0.5} set={set('tagRange')} /><Num label="Biggest single-tag jump" unit="m" value={t.tagJump} min={0.05} set={set('tagJump')} hint="A reading from one tag that moves the robot farther than this is ignored." /><Num label="Go around after" unit="s" value={t.stuckTime} min={0} max={5} step={0.1} set={set('stuckTime')} hint="How long it can push without moving before it backs off and goes around. 0 turns this off." /><Num label="Suspect a missing tag after" unit="s" value={t.tagWait} min={0} max={10} step={0.1} set={set('tagWait')} hint="A tag should be in view but hasn't been seen for this long, so it may be stuck with its wheels spinning. 0 turns this off." /></div></>
}

export function FieldDialog() {
  const p = useApp((s) => s.project), f = p.field
  const file = (accept: string, done: (f: File) => Promise<void>) => { const i = document.createElement('input'); i.type = 'file'; i.accept = accept; i.onchange = () => { const x = i.files?.[0]; if (x) done(x).catch(oops) }; i.click() }
  const im = f.image
  return <Frame title="Field">
    <div className="grid2"><Text label="Name" value={f.name} set={(v) => edit((q) => { q.field.name = v })} /><Num label="Auto length" unit="s" value={p.autoSeconds} min={1} step={1} dp={1} set={(v) => edit((q) => { q.autoSeconds = v! })} /></div>
    <p className="hint">New game? Import the field file from WPILib, add a picture if you like, then draw the walls with the wall tool on the map. {f.tags.length} AprilTags and {f.shapes.length} shapes now.</p>
    <div className="btns"><button className="primary" onClick={() => file('.json', async (x) => { const nf = importWpilibField(await x.text(), getState().project.field); edit((q) => { q.field = nf }); say(`Loaded ${nf.name} with ${nf.tags.length} tags.`) })}>Import WPILib field file</button>
      <button onClick={() => file('image/*', async (x) => { const data = await new Promise<string>((ok) => { const r = new FileReader(); r.onload = () => ok(String(r.result)); r.readAsDataURL(x) }); const g = new Image(); g.src = data; await g.decode(); edit((q) => { q.field.image = { data, left: 0, top: 0, right: g.naturalWidth, bottom: g.naturalHeight } }) })}>Add a picture</button>
      <button onClick={() => { setUI({ dialog: null, tool: 'wall' }) }}>Edit walls on the map</button></div>
    {im && <><h4>Picture edges, in pixels<span /><button className="icon" title="Remove picture" onClick={() => edit((q) => { q.field.image = null })}><Icon n="trash" /></button></h4><div className="grid2">{(['left', 'right', 'top', 'bottom'] as const).map((k) => <Num key={k} label={k[0].toUpperCase() + k.slice(1)} unit="px" dp={0} step={1} value={im[k]} set={(v) => edit((q) => { q.field.image![k] = v! })} />)}</div><p className="hint">Where the edges of the playing field are in the picture. WPILib's field files list these.</p></>}
    <More title="Size and symmetry"><div className="grid2"><Num label="Length" unit="m" dp={3} min={1} value={f.length} set={(v) => edit((q) => { q.field.length = v! })} /><Num label="Width" unit="m" dp={3} min={1} value={f.width} set={(v) => edit((q) => { q.field.width = v! })} /></div><Select label="Red side is" value={f.symmetry} set={(v) => edit((q) => { q.field.symmetry = v })} options={[['rotate', 'Blue turned halfway around (2022, 2025, 2026)'], ['mirror', 'A mirror image of blue (2023, 2024)']]} /><Select label="Robot code measures from" value={f.origin} set={(v) => edit((q) => { q.field.origin = v })} options={[['corner', 'The blue corner (2026 and earlier)'], ['center', 'The middle of the field']]} /></More>
    <button onClick={() => edit((q) => { q.field = rebuiltField() })}>Reset to 2026 REBUILT</button>
  </Frame>
}

export function ExportDialog() {
  const p = useApp((s) => s.project), [done, setDone] = useState<{ count: number; added: string[]; needsPhoton: boolean } | null>(null), [busy, setBusy] = useState(false), [, bump] = useState(0)
  const snippet = setupSnippet(p)
  const go = async () => { setBusy(true); try { setDone(await send(getState().project)) } catch (e) { oops(e) } setBusy(false) }
  return <Frame title="Send to robot">
    <Folder after={() => bump((n) => n + 1)} />
    <div className="btns"><button className="primary" disabled={!getLink() || busy} onClick={go}><Icon n="send" />{busy ? 'Writing files' : 'Put it in my robot project'}</button><button onClick={() => download('stealthyplot-robot-files.zip', zip(buildFiles(p, null).files), 'application/zip')}>Download as a zip</button>
      {getLink() && <button onClick={async () => { try { const t = await readLinkedProject(); if (t) { replaceProject(readProject(t)); say('Opened the autos from your robot project.') } else say('That robot project has no StealthyPlot autos yet.') } catch (e) { oops(e) } }}>Open its autos here</button>}</div>
    {done && <div className="ok"><b>{done.count} files written.</b> {done.added.length ? `New empty functions in AutoFunctions.java: ${done.added.join(', ')}. Fill them in in VS Code, then deploy.` : 'Deploy from VS Code as usual.'}</div>}
    {done?.needsPhoton && <div className="notice" role="alert">This project doesn't have PhotonLib yet, so it won't build. Add it in VS Code with WPILib: Manage Vendor Libraries.</div>}
    <More title="First time only: connect it to RobotContainer" open={!done}><p className="hint">For a CTRE swerve project from Tuner X. Change the names if yours differ.</p><pre>{snippet}</pre><button onClick={() => navigator.clipboard.writeText(snippet).then(() => say('Copied.'), oops)}><Icon n="copy" />Copy</button></More>
  </Frame>
}

export function ImportDialog({ as }: { as: 'mine' | 'other' }) {
  const [done, setDone] = useState<ImportResult | null>(null), [over, setOver] = useState(false), [bad, setBad] = useState(''), mine = as === 'mine'
  const take = async (list: FileList | null) => { if (!list?.length) return; setBad(''); try { setDone(await importFiles([...list], as)) } catch (e) { setDone(null); setBad((e as Error).message) } }
  const pick = (folder: boolean) => { const i = document.createElement('input'); i.type = 'file'; if (folder) i.webkitdirectory = true; else { i.multiple = true; i.accept = '.path,.auto,.traj,.chor,.json' } i.onchange = () => void take(i.files); i.click() }
  const size = done && Object.keys(done.robot).length > 0
  return <Frame title={mine ? 'Import from another planner' : 'Add a robot from a file'}>
    <p className="hint">{mine ? 'Bring in paths from PathPlanner, Choreo or BLine as autos you can edit.' : "Open an alliance partner's paths, whichever planner they use: StealthyPlot, PathPlanner, Choreo or BLine."}</p>
    <div className={`dropzone ${over ? 'over' : ''}`} onDragOver={(e) => { e.preventDefault(); setOver(true) }} onDragLeave={() => setOver(false)} onDrop={(e) => { e.preventDefault(); setOver(false); void take(e.dataTransfer.files) }}>
      <span>Drop files here</span><div className="btns"><button className="primary" onClick={() => pick(false)}>Pick files</button><button onClick={() => pick(true)}>Pick a whole folder</button></div></div>
    {bad && <div className="notice" role="alert">{bad}</div>}
    {done && <div className={done.added.length ? 'ok' : 'notice'} role="status"><b>{done.added.length ? `${mine ? 'Added' : 'Added a robot with'} ${done.added.length} auto${done.added.length > 1 ? 's' : ''}.` : 'Nothing could be added.'}</b> {done.added.join(', ')}{done.notes.length > 0 && <ul>{done.notes.map((n) => <li key={n}>{n}</li>)}</ul>}</div>}
    {mine && size && <button onClick={() => { edit((q) => { Object.assign(q.robot, done.robot) }); say('Robot updated.') }}>Use the robot size and weight from these files</button>}
    <More title="Which files to pick" open={!done}><dl className="files"><div><dt>PathPlanner</dt><dd>The whole <code>deploy/pathplanner</code> folder, or an <code>.auto</code> file with the <code>.path</code> files it uses.</dd></div><div><dt>Choreo</dt><dd><code>.traj</code> files, after generating them in Choreo.</dd></div><div><dt>BLine</dt><dd>The <code>deploy/autos</code> folder, or path files from it.</dd></div></dl>
      <p className="hint">Shapes, headings, events and speed limits are kept. Times can differ, because StealthyPlot plans the speeds for your robot itself.</p></More>
  </Frame>
}

export function Help() {
  const k: [string, string][] = [['V', 'Select and move'], ['D', 'Drive here'], ['A', 'Action on a path'], ['W', 'Walls'], ['Space', 'Play or pause'], ['Delete', 'Delete the selected step or point'], ['⌘/Ctrl Z', 'Undo'], ['⌘/Ctrl D', 'Duplicate step'], ['⌘/Ctrl S', 'Save file']]
  return <Frame title="How it works">
    <ol className="how"><li><b>Click to drive.</b> Pick Drive here and click the map. Drag while clicking to set which way the robot faces.</li><li><b>Go around things.</b> Pull a plus on the line to add a waypoint, or press the plus next to Waypoints and click the map as many times as you need.</li><li><b>Drives join up.</b> Two drives in a row flow into each other without stopping. Change that under More for this drive.</li><li><b>Add actions.</b> Shoot, intake, or anything else. Each one is a function in your robot code.</li><li><b>Add decisions.</b> Ask a sensor, the clock, or the cameras, and give each answer its own steps.</li><li><b>Make it faster.</b> The planner reshapes the curves for your robot's real motors and grip.</li><li><b>Rejoin after a decision.</b> End one side with Rejoin a path, then click where it should merge into another path.</li><li><b>Check your partners.</b> Other robots, above the map, draws up to a full 3v3 match on top of your auto and marks where robots would meet.</li><li><b>Bring in other planners' files.</b> File, Import from another planner opens PathPlanner, Choreo and BLine paths.</li><li><b>Send to robot.</b> It writes the files for you.</li></ol>
    <p className="hint">On the field, the robot plans each drive from where the AprilTags say it is. If it gets bumped, it corrects. If something blocks it, it backs off and goes around. Decisions like "enough time to finish?" use the real clock.</p>
    <h4>Keys</h4><dl className="keys">{k.map(([a, b]) => <div key={a}><dt>{a}</dt><dd>{b}</dd></div>)}</dl>
  </Frame>
}
