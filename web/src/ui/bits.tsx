import { useEffect, useRef, useState, type ReactNode } from 'react'
import type { Arg, Check, Param, Project } from '../core/types.ts'

// Open menus and dialogs, newest last. Escape closes only the newest, and nothing else sees the key.
const open: { current: () => void }[] = []
addEventListener('keydown', (e) => {
  const top = open[open.length - 1]
  if (e.key === 'Escape' && top) { e.stopImmediatePropagation(); top.current() }
}, true)
export function useEscape(on: boolean, close: () => void) {
  const f = useRef(close)
  f.current = close
  useEffect(() => { if (!on) return; open.push(f); return () => { open.splice(open.indexOf(f), 1) } }, [on])
}

export const DEG = 180 / Math.PI
const P: Record<string, string> = {
  cursor: 'M5 3l14 8-6 2-3 6z', drive: 'M4 19c0-9 16-5 16-14M4 19h.01M20 5h.01', bolt: 'M13 2L5 14h6l-1 8 8-12h-6z', wall: 'M3 5h18v14H3zM3 12h18M9 5v7M15 12v7',
  join: 'M6 3v5l6 5v8M18 3v5l-6 5', fork: 'M12 3v6M12 9l-6 5v7M12 9l6 5v7', loop: 'M4 12a8 8 0 0114-5l2 2M20 4v5h-5M20 12a8 8 0 01-14 5l-2-2M4 20v-5h5', clock: 'M12 7v5l3 2M21 12a9 9 0 11-18 0 9 9 0 0118 0z', eye: 'M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12zM15 12a3 3 0 11-6 0 3 3 0 016 0z',
  block: 'M4 8h4a2 2 0 114 0h8v11H4z', code: 'M8 7l-5 5 5 5M16 7l5 5-5 5', refresh: 'M20 11a8 8 0 10-2 6M20 5v6h-6', save: 'M5 4h11l3 3v13H5zM8 4v5h7V4M8 20v-6h8v6', folder: 'M3 6h6l2 2h10v11H3z', send: 'M4 12l16-8-6 16-3-7z',
  lanes: 'M7 4v16M17 4v16M3 8h8M13 16h8', stop: 'M6 6h12v12H6z', play: 'M7 4l13 8-13 8z', pause: 'M7 4v16M17 4v16', back: 'M6 5v14M19 5L9 12l10 7z', undo: 'M9 14L4 9l5-5M4 9h10a6 6 0 010 12h-3', redo: 'M15 14l5-5-5-5M20 9H10a6 6 0 000 12h3',
  plus: 'M12 5v14M5 12h14', trash: 'M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13', copy: 'M9 9h11v11H9zM5 15H4V4h11v1', x: 'M6 6l12 12M18 6L6 18', fit: 'M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5', robot: 'M5 8h14v11H5zM12 8V4M9 13h.01M15 13h.01', up: 'M12 19V5M6 11l6-6 6 6', down: 'M12 5v14M6 13l6 6 6-6', fast: 'M4 5l8 7-8 7zM12 5l8 7-8 7z', help: 'M9 9a3 3 0 115 2c-1 1-2 1.500-2 3M12 18h.01', pin: 'M12 21s7-6 7-11a7 7 0 10-14 0c0 5 7 11 7 11z',
}
export const Icon = ({ n, s = 16 }: { n: string; s?: number }) => <svg width={s} height={s} viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.9" strokeLinecap="round" strokeLinejoin="round" aria-hidden><path d={P[n] ?? P.plus} /></svg>

const show = (v: number | null, dp: number) => (v === null ? '' : String(Math.round(v * 10 ** dp) / 10 ** dp))
/** Number box. scale converts stored units to shown units (e.g. radians to degrees). */
export function Num({ label, value, set, unit, scale = 1, step = 0.1, min, max, dp = 2, empty, hint }: {
  label: string; value: number | null; set: (v: number | null) => void; unit?: string; scale?: number; step?: number; min?: number; max?: number; dp?: number; empty?: string; hint?: string
}) {
  const shown = show(value === null ? null : value * scale, dp)
  const [t, setT] = useState(shown), focus = useRef(false)
  useEffect(() => { if (!focus.current) setT(shown) }, [shown])
  const put = (n: number) => { const v = Math.min(max ?? Infinity, Math.max(min ?? -Infinity, n)); set(v / scale); return v }
  const commit = () => {
    focus.current = false
    if (t.trim() === '' && empty !== undefined) { if (value !== null) set(null); return }
    const n = parseFloat(t.replace(',', '.'))
    if (Number.isFinite(n)) { if (show(n, dp) !== shown) setT(show(put(n), dp)); else setT(shown) } else setT(shown)
  }
  return <label className="num" title={hint}><span>{label}</span><div>
    <input inputMode="decimal" value={t} placeholder={empty} onFocus={(e) => { focus.current = true; e.target.select() }} onChange={(e) => setT(e.target.value)} onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === 'Enter') (e.target as HTMLInputElement).blur()
        if (e.key === 'ArrowUp' || e.key === 'ArrowDown') { e.preventDefault(); const n = (parseFloat(t) || 0) + (e.key === 'ArrowUp' ? 1 : -1) * step * (e.shiftKey ? 10 : 1); setT(show(put(n), dp)) }
      }} />{unit && <i>{unit}</i>}</div></label>
}
export function Text({ label, value, set, area, mono, placeholder }: { label: string; value: string; set: (v: string) => void; area?: number; mono?: boolean; placeholder?: string }) {
  const [t, setT] = useState(value), focus = useRef(false)
  useEffect(() => { if (!focus.current) setT(value) }, [value])
  const props = { value: t, placeholder, spellCheck: !mono, className: mono ? 'mono' : '', onFocus: () => { focus.current = true }, onChange: (e: { target: { value: string } }) => setT(e.target.value), onBlur: () => { focus.current = false; if (t !== value) set(t) } }
  return <label className="text"><span>{label}</span>{area ? <textarea rows={area} {...props} /> : <input {...props} onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur() }} />}</label>
}
export const Select = <T extends string>({ label, value, set, options }: { label: string; value: T; set: (v: T) => void; options: [T, string][] }) =>
  <label className="text"><span>{label}</span><select value={value} onChange={(e) => set(e.target.value as T)}>{options.map(([v, l]) => <option key={v} value={v}>{l}</option>)}</select></label>
/** Boxes for a function's inputs. */
export function Args({ params, value, set }: { params: Param[]; value: Arg[]; set: (v: Arg[]) => void }) {
  if (!params.length) return null
  const put = (i: number, v: Arg) => set(params.map((q, j) => (j === i ? v : value[j] ?? (q.type === 'boolean' ? false : q.type === 'text' ? '' : 0))))
  return <div className="grid2">{params.map((q, i) => q.type === 'boolean' ? <Toggle key={q.name} label={q.name} on={!!value[i]} set={(v) => put(i, v)} />
    : q.type === 'text' ? <Text key={q.name} label={q.name} value={String(value[i] ?? '')} set={(v) => put(i, v)} />
    : <Num key={q.name} label={q.name} value={Number(value[i] ?? 0)} dp={q.type === 'int' ? 0 : 4} step={1} set={(v) => put(i, v ?? 0)} />)}</div>
}
export const Toggle = ({ label, on, set, hint }: { label: string; on: boolean; set: (v: boolean) => void; hint?: string }) =>
  <label className="toggle" title={hint}><input type="checkbox" checked={on} onChange={(e) => set(e.target.checked)} /><b /><span>{label}</span></label>
export const More = ({ title = 'More', children, open }: { title?: string; children: ReactNode; open?: boolean }) =>
  <details className="more" open={open}><summary>{title}</summary><div className="stack">{children}</div></details>

export function describeCheck(p: Project, c: Check | null): string {
  if (!c) return ''
  const n = c.not
  switch (c.kind) {
    case 'condition': return `${n ? 'Not: ' : ''}${p.conditions.find((q) => q.id === c.id)?.name ?? 'Pick a condition'}?`
    case 'timeLeft': return n ? `${c.seconds} s or less left?` : `More than ${c.seconds} s left?`
    case 'canFinish': return n ? 'Not enough time to finish this?' : 'Enough time to finish this?'
    case 'tag': return `${n ? "Can't see" : 'Sees'} ${c.tag ? `tag ${c.tag}` : 'any tag'}?`
    case 'zone': return `${n ? 'Outside' : 'Inside'} the marked area?`
  }
}
