import { useEffect, useRef } from 'react'
import { hitDepth } from '../core/collide.ts'
import { flipPose, poseOf, type Size } from '../core/conflicts.ts'
import { aimedAt, replayPose, rowAt } from '../core/replay.ts'
import { joinTargets } from '../core/join.ts'
import { allSteps, poseAt, visibleTags, type Span } from '../core/flow.ts'
import { resolveHandles, sampleAt, timeAtFraction, type Trajectory } from '../core/path.ts'
import { uid, type DriveStep, type FieldShape, type Pose, type RejoinStep, type XY } from '../core/types.ts'
import { autoIn, currentAuto, driveTo, edit, editStep, endGroup, getGhosts, getMeetings, getRoutes, getRun, getState, moveSpot, movePoint, nearestFraction as nearest, nearestJoin, linkOf, newPoint, pathOf, putPoint, setUI, startOf, stepIn, useApp } from '../store.ts'

interface View { k: number; ox: number; oy: number }
type Hit =
  | { t: 'start' } | { t: 'startTurn' }
  | { t: 'point'; step: string; id: string } | { t: 'turn'; step: string; id: string }
  | { t: 'handle'; step: string; id: string | null; side: 'in' | 'out' }
  | { t: 'event'; step: string; id: string; end: boolean }
  | { t: 'aim'; step: string } | { t: 'shape'; id: string } | { t: 'shapeSize'; id: string }
  | { t: 'join'; step: string }
  | { t: 'path'; step: string; seg: number; f: number }

const C = { bg: '#0e1316', carpet: '#151b1f', line: '#e8edf0', blue: '#2b4bd6', red: '#c93a3a', none: '#8a7433', point: '#ff9f45', path: '#5b9dff', tag: '#dfe6ea', bad: '#ff5c5c', sel: '#ffffff', real: '#d0a2ff' }
const ramp = (u: number) => {
  const a = [[74, 112, 245], [58, 201, 196], [255, 216, 77]], x = Math.max(0, Math.min(1, u)) * 2, i = Math.min(1, Math.floor(x)), f = x - i
  return `rgb(${a[i].map((v, j) => Math.round(v + (a[i + 1][j] - v) * f)).join()})`
}
const view: { v: View | null; /** the last one that was fitted, not moved by hand */ fitted: View | null } = { v: null, fitted: null }
let picture: { src: string; img: HTMLImageElement } | null = null

export function fitView() { view.v = null; setUI({}) }

export function FieldCanvas() {
  const ref = useRef<HTMLCanvasElement>(null)
  const s = useApp((q) => q)
  const drag = useRef<{ hit: Hit | null; from: XY; last: XY; moved: boolean; box?: XY; pan: boolean; turned?: boolean } | null>(null)
  const hover = useRef<Hit | null>(null)
  const mouse = useRef<XY | null>(null)

  const fit = (w: number, h: number): View => {
    const f = getState().project.field, m = getState().ui.live && w > 1000 ? 344 : 24, left = 74, top = 60, bottom = 34
    const k = Math.min((w - m - left) / f.length, (h - top - bottom) / f.width)
    return { k, ox: left + (w - m - left - f.length * k) / 2, oy: top + (h - top - bottom - f.width * k) / 2 + f.width * k }
  }
  const V = () => { const c = ref.current!; return (view.v ??= view.fitted = fit(c.clientWidth, c.clientHeight)) }
  const toW = (e: { clientX: number; clientY: number }): XY => {
    const b = ref.current!.getBoundingClientRect(), v = V()
    return { x: (e.clientX - b.left - v.ox) / v.k, y: -(e.clientY - b.top - v.oy) / v.k }
  }

  const selectedDrive = () => {
    const st = getState(), id = st.ui.step, d = id ? stepIn(st.project, id) : undefined
    return d?.type === 'drive' ? d : null
  }
  const selectedSpan = (d: DriveStep): { tr: Trajectory; from: Span['from']; run: DriveStep } | null => {
    const f = (l: Span[]) => l.find((q) => q.stepId === d.id && q.tr)
    const q = f(getRun().spans) ?? getRoutes().map((r) => f(r.run.spans)).find(Boolean)
    return q?.tr ? { tr: q.tr, from: q.from, run: q.drive ?? d } : null
  }

  /** Where each rejoin merges in. */
  const joins = () => allSteps(currentAuto().steps).flatMap((r) => {
    const tr = r.type === 'rejoin' ? pathOf(r.drive) : undefined
    return r.type === 'rejoin' && tr ? [{ r, tr, at: sampleAt(tr, timeAtFraction(tr, r.at)) }] : []
  })

  const hitTest = (w: XY): Hit | null => {
    const st = getState(), k = V().k, near = (a: XY, r: number) => Math.hypot(a.x - w.x, a.y - w.y) * k < r
    const auto = currentAuto(), nose = robotNose()
    if (st.ui.tool === 'wall') {
      const sel = st.project.field.shapes.find((z) => z.id === st.ui.shape)
      if (sel && near({ x: sel.x + sel.w / 2, y: sel.y - sel.h / 2 }, 10)) return { t: 'shapeSize', id: sel.id }
      const z = [...st.project.field.shapes].reverse().find((q) => Math.abs(q.x - w.x) < q.w / 2 && Math.abs(q.y - w.y) < q.h / 2)
      return z ? { t: 'shape', id: z.id } : null
    }
    const js = joins(), picked = js.find((j) => j.r.id === st.ui.step)
    if (picked && near(picked.at, 13)) return { t: 'join', step: picked.r.id }
    const d = selectedDrive()
    if (d) {
      const q = selectedSpan(d)
      if (d.aim && near(d.aim, 11)) return { t: 'aim', step: d.id }
      if (q) {
        for (const e of d.events) {
          if (e.to !== null && near(sampleAt(q.tr, timeAtFraction(q.tr, e.to)), 8)) return { t: 'event', step: d.id, id: e.id, end: true }
          if (near(sampleAt(q.tr, timeAtFraction(q.tr, e.at)), 9)) return { t: 'event', step: d.id, id: e.id, end: false }
        }
        if (d.points.length && !q.tr.spin) {
          const hs = resolveHandles(q.from, q.run.startOut, q.run.points)
          const pi = d.points.findIndex((p) => p.id === st.ui.point)
          if (pi >= 0) {
            const p = d.points[pi]
            if (near({ x: p.x + hs[pi].in.x, y: p.y + hs[pi].in.y }, 8)) return { t: 'handle', step: d.id, id: p.id, side: 'in' }
            if (hs[pi + 1] && near({ x: p.x + hs[pi + 1].out.x, y: p.y + hs[pi + 1].out.y }, 8)) return { t: 'handle', step: d.id, id: p.id, side: 'out' }
          }
          if (pi <= 0 && q.from.speed < 0.05 && near({ x: q.from.x + hs[0].out.x, y: q.from.y + hs[0].out.y }, 8)) return { t: 'handle', step: d.id, id: null, side: 'out' }
        }
      }
      for (const p of d.points) if (p.h !== null && near({ x: p.x + Math.cos(p.h) * nose, y: p.y + Math.sin(p.h) * nose }, 9)) return { t: 'turn', step: d.id, id: p.id }
      for (const p of [...d.points].reverse()) if (near(p, 12)) return { t: 'point', step: d.id, id: p.id }
    }
    for (const j of js) if (near(j.at, 11)) return { t: 'join', step: j.r.id }
    if (near({ x: auto.start.x + Math.cos(auto.start.h) * nose, y: auto.start.y + Math.sin(auto.start.h) * nose }, 9)) return { t: 'startTurn' }
    for (const q of [...allSteps(auto.steps)].reverse()) if (q.type === 'drive') for (const p of [...q.points].reverse()) if (near(p, 11)) return { t: 'point', step: q.id, id: p.id }
    if (near(auto.start, 14)) return { t: 'start' }
    let best: Hit | null = null, bd = 9
    const shown: Pick<Span, 'tr' | 'stepId' | 'drive'>[] = d ? [selectedSpan(d)].filter(Boolean).map((q) => ({ tr: q!.tr, stepId: d.id })) : []
    for (const q of [...shown, ...getRun().spans, ...getRoutes().flatMap((r) => r.run.spans)]) if (q.tr && !q.tr.spin) for (let i = 0; i < q.tr.n; i++) {
      if ('drive' in q && q.drive?.joins && i > q.tr.anchors[1]) break // past the rejoin spot it is the other drive's path
      const dd = Math.hypot(q.tr.x[i] - w.x, q.tr.y[i] - w.y) * k
      if (dd < bd - 0.01) { bd = dd; let seg = 0; while (q.tr.anchors[seg + 1] < i) seg++; best = { t: 'path', step: q.stepId, seg, f: q.tr.s[i] / q.tr.length } }
    }
    return best
  }
  const robotNose = () => getState().project.robot.length / 2 + 0.16

  const down = (e: React.PointerEvent) => {
    ref.current!.setPointerCapture(e.pointerId)
    const w = toW(e), st = getState()
    const pan = e.button === 1 || e.button === 2
    const hit = pan || st.ui.pick ? null : hitTest(w)
    drag.current = { hit, from: w, last: { x: e.clientX, y: e.clientY }, moved: false, pan }
    if (pan || st.ui.pick) return
    if (st.ui.tool === 'action' && hit?.t === 'path') return
    if (st.ui.tool === 'drive' && (!hit || hit.t === 'path')) { drag.current.hit = null; return }
    if (!hit) return
    if (hit.t === 'point' || hit.t === 'turn') setUI({ step: hit.step, point: hit.id, shape: null })
    else if (hit.t === 'path' || hit.t === 'join') setUI({ step: hit.step, point: null, shape: null })
    else if (hit.t === 'shape') setUI({ shape: hit.id, step: null, point: null })
    else if (hit.t === 'start' || hit.t === 'startTurn') setUI({ step: null, point: null, shape: null })
  }

  const snap = (v: number, on: boolean) => (on ? Math.round(v / (Math.PI / 12)) * (Math.PI / 12) : v)
  const inField = (p: XY): XY => { const f = getState().project.field; return { x: round(Math.max(0, Math.min(f.length, p.x))), y: round(Math.max(0, Math.min(f.width, p.y))) } }

  const move = (e: React.PointerEvent) => {
    const w = toW(e), d = drag.current
    mouse.current = w
    if (!d) { hover.current = hitTest(w); cursor(); draw(); return }
    if (!d.moved && Math.hypot(e.clientX - d.last.x, e.clientY - d.last.y) < 4) return
    d.moved = true
    const st = getState(), p = inField(w), h = d.hit
    if (d.pan || (!h && st.ui.tool !== 'wall' && !(st.ui.pick?.kind === 'rect') && st.ui.tool !== 'drive')) {
      const v = V(); view.v = { ...v, ox: v.ox + e.clientX - d.last.x, oy: v.oy + e.clientY - d.last.y }
      d.last = { x: e.clientX, y: e.clientY }; draw(); return
    }
    if (!h) { d.box = w; draw(); return } // drawing a box, or dragging out a heading
    const key = 'drag'
    switch (h.t) {
      case 'start': edit((q) => { const a = autoIn(q); a.start.x = p.x; a.start.y = p.y }, key); break
      case 'startTurn': edit((q) => { const a = autoIn(q); a.start.h = snap(Math.atan2(w.y - a.start.y, w.x - a.start.x), !e.altKey) }, key); break
      case 'point': edit((q) => { movePoint(q, h.step, h.id, p); const pt = (stepIn(q, h.step) as DriveStep).points.find((x) => x.id === h.id); if (pt) pt.keep = true }, key); break
      case 'turn': edit((q) => {
        const pt = (stepIn(q, h.step) as DriveStep).points.find((x) => x.id === h.id)!
        pt.h = snap(Math.atan2(w.y - pt.y, w.x - pt.x), !e.altKey)
        if (pt.spot) moveSpot(q, pt.spot, { h: pt.h })
      }, key); break
      case 'handle': {
        const from = startOf(h.step)!, next = linkOf(h.step)?.next.id
        editStep<DriveStep>(h.step, (s2, q) => {
          const hs = resolveHandles(from, s2.startOut, s2.points)
          const i = s2.points.findIndex((x) => x.id === h.id)
          if (i < 0) { s2.startOut = { x: w.x - from.x, y: w.y - from.y }; return }
          // The next drive carries on in this direction, so its own start handle gives way.
          const after = i === s2.points.length - 1 && next ? stepIn(q, next) : undefined
          if (after?.type === 'drive') after.startOut = null
          const pt = s2.points[i], v = { x: w.x - pt.x, y: w.y - pt.y }, m = Math.hypot(v.x, v.y) || 1
          const other = h.side === 'in' ? hs[i + 1]?.out : hs[i].in
          pt[h.side] = v
          if (other) { // keep the curve smooth through the point
            const l = Math.hypot(other.x, other.y)
            pt[h.side === 'in' ? 'out' : 'in'] = { x: (-v.x / m) * l, y: (-v.y / m) * l }
          }
        }, key); break
      }
      case 'event': {
        const q = selectedSpan(stepIn(st.project, h.step) as DriveStep); if (!q) break
        const f = nearest(q.tr, w).at
        editStep<DriveStep>(h.step, (s2) => {
          const ev = s2.events.find((x) => x.id === h.id)!
          if (h.end) ev.to = Math.max(ev.at, f); else { const len = ev.to !== null ? ev.to - ev.at : 0; ev.at = f; if (ev.to !== null) ev.to = Math.min(1, f + len) }
        }, key); break
      }
      case 'join': editStep<RejoinStep>(h.step, (r) => { const tr = pathOf(r.drive); if (tr) r.at = Math.round(nearest(tr, w).at * 100) / 100 }, key); break
      case 'aim': editStep<DriveStep>(h.step, (s2) => { if (s2.aim) { s2.aim.x = p.x; s2.aim.y = p.y } }, key); break
      case 'shape': { const dx = w.x - d.from.x, dy = w.y - d.from.y; d.from = w; edit((q) => { const z = q.field.shapes.find((x) => x.id === h.id)!; z.x += dx; z.y += dy }, key); break }
      case 'shapeSize': edit((q) => {
        const z = q.field.shapes.find((x) => x.id === h.id)!, l = z.x - z.w / 2, t = z.y + z.h / 2
        z.w = Math.max(0.05, w.x - l); z.h = Math.max(0.05, t - w.y); z.x = l + z.w / 2; z.y = t - z.h / 2
      }, key); break
      case 'path': {
        if (st.ui.tool === 'action' || stepIn(st.project, h.step)?.type !== 'drive') break
        // Pulling on the line bends it: add a point there and keep dragging that.
        const np = { ...newPoint(p), keep: true }
        editStep<DriveStep>(h.step, (s2) => putPoint(s2, h.seg, np), key)
        d.hit = { t: 'point', step: h.step, id: np.id }
        setUI({ step: h.step, point: np.id })
      }
    }
  }

  const up = (e: React.PointerEvent) => {
    const d = drag.current, st = getState(), w = toW(e)
    drag.current = null; endGroup()
    if (!d || d.pan) { draw(); return }
    if (st.ui.pick) {
      const k = st.ui.pick
      if (k.kind === 'point' && !d.moved) { setUI({ pick: null }); k.done(inField(w), inField(w)) } else if (k.kind === 'rect' && d.moved) { setUI({ pick: null }); k.done(inField(d.from), inField(w)) }
      draw(); return
    }
    if (st.ui.tool === 'wall' && !d.hit) {
      if (d.box) {
        const a = inField(d.from), b = inField(w)
        const z: FieldShape = { id: uid(), name: 'Wall', kind: 'wall', side: 'none', x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, w: Math.max(0.05, Math.abs(a.x - b.x)), h: Math.max(0.05, Math.abs(a.y - b.y)) }
        edit((p) => { p.field.shapes.push(z) }); setUI({ shape: z.id })
      } else setUI({ shape: null })
      draw(); return
    }
    if (st.ui.tool === 'drive' && !d.hit) {
      const at = inField(d.from)
      const h = d.box ? snap(Math.atan2(w.y - d.from.y, w.x - d.from.x), !e.altKey) : null
      const sel = selectedDrive()
      if (e.shiftKey && sel) {
        const np = { ...newPoint(at, h, 0), keep: true }
        editStep<DriveStep>(sel.id, (s2) => { const l = s2.points[s2.points.length - 1]; if (l) { l.in = null; l.slack ||= l.spot ? 0 : 0.15 } s2.points.push(np) })
        setUI({ point: np.id })
      } else driveTo(at, h)
      return
    }
    if (st.ui.tool === 'action' && !d.moved) {
      if (d.hit?.t === 'path') {
        const { step, f } = d.hit, a = st.project.actions[0]
        if (stepIn(st.project, step)?.type !== 'drive') { setUI({ note: 'Add a drive before the rejoin to run an action here.' }); return }
        if (!a) { setUI({ dialog: 'actions' }); return }
        editStep<DriveStep>(step, (s2) => { s2.events.push({ id: uid(), action: a.id, at: f, to: null }) })
        setUI({ step, point: null, tool: 'select' })
      } else setUI({ note: 'Click on a path line to run an action there.' })
      return
    }
    if (!d.hit && !d.moved) setUI({ step: null, point: null, shape: null })
    draw()
  }

  const wheel = (e: WheelEvent) => {
    e.preventDefault()
    const v = V(), b = ref.current!.getBoundingClientRect(), mx = e.clientX - b.left, my = e.clientY - b.top
    if (!e.ctrlKey && !e.metaKey && Math.abs(e.deltaX) > 0 && e.deltaMode === 0) { view.v = { ...v, ox: v.ox - e.deltaX, oy: v.oy - e.deltaY }; draw(); return }
    const k = Math.max(12, Math.min(900, v.k * Math.exp(-e.deltaY * (e.ctrlKey ? 0.01 : 0.0016)))), r = k / v.k
    view.v = { k, ox: mx - (mx - v.ox) * r, oy: my - (my - v.oy) * r }
    draw()
  }
  const cursor = () => {
    const st = getState(), h = hover.current
    ref.current!.style.cursor = st.ui.pick || st.ui.tool === 'drive' ? 'crosshair' : st.ui.tool === 'wall' && !h ? 'crosshair' : h ? (h.t === 'path' ? (st.ui.tool === 'action' ? 'copy' : 'pointer') : 'grab') : 'default'
  }

  const draw = () => {
    const c = ref.current; if (!c) return
    const g = c.getContext('2d')!, dpr = devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight
    if (!W || !H) return
    if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr) }
    const st = getState(), p = st.project, f = p.field, ui = st.ui, v = V(), k = v.k
    const X = (x: number) => v.ox + x * k, Y = (y: number) => v.oy - y * k
    g.setTransform(dpr, 0, 0, dpr, 0, 0)
    g.fillStyle = C.bg; g.fillRect(0, 0, W, H)
    g.lineJoin = 'round'; g.lineCap = 'round'
    g.fillStyle = C.carpet; g.fillRect(X(0), Y(f.width), f.length * k, f.width * k)
    if (f.image) {
      if (picture?.src !== f.image.data) { const img = new Image(); img.onload = draw; img.src = f.image.data; picture = { src: f.image.data, img } }
      const m = f.image, i = picture.img
      if (i.complete && i.naturalWidth) g.drawImage(i, m.left, m.top, m.right - m.left, m.bottom - m.top, X(0), Y(f.width), f.length * k, f.width * k)
    } else {
      g.strokeStyle = '#1f282e'; g.lineWidth = 1; g.beginPath()
      for (let x = 1; x < f.length; x++) { g.moveTo(X(x), Y(0)); g.lineTo(X(x), Y(f.width)) }
      for (let y = 1; y < f.width; y++) { g.moveTo(X(0), Y(y)); g.lineTo(X(f.length), Y(y)) }
      g.stroke()
      g.strokeStyle = C.line; g.globalAlpha = 0.55; g.lineWidth = 1.5; g.beginPath(); g.moveTo(X(f.length / 2), Y(0)); g.lineTo(X(f.length / 2), Y(f.width)); g.stroke(); g.globalAlpha = 1
    }
    const col = (z: FieldShape) => (z.side === 'blue' ? C.blue : z.side === 'red' ? C.red : C.none)
    for (const z of f.shapes) {
      const x = X(z.x - z.w / 2), y = Y(z.y + z.h / 2), w = z.w * k, h = z.h * k
      g.globalAlpha = f.image ? 0.25 : z.kind === 'wall' ? 0.85 : z.kind === 'slow' ? 0.32 : 0.28
      g.fillStyle = col(z); g.fillRect(x, y, w, h); g.globalAlpha = 1
      if (z.kind !== 'mark') { g.strokeStyle = col(z); g.lineWidth = 1.5; g.setLineDash(z.kind === 'slow' ? [5, 4] : []); g.strokeRect(x, y, w, h); g.setLineDash([]) }
      if (ui.tool === 'wall' && ui.shape === z.id) { g.strokeStyle = C.sel; g.lineWidth = 2; g.strokeRect(x, y, w, h); dot(g, x + w, y + h, 5, C.sel) }
      if (w > 34 && h > 16 && z.kind !== 'mark') { g.fillStyle = '#ffffffb8'; g.font = '600 10.5px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(z.name, x + w / 2, y + h / 2) }
    }
    g.strokeStyle = C.line; g.lineWidth = 2.5; g.strokeRect(X(0), Y(f.width), f.length * k, f.width * k)

    const run = getRun(), auto = currentAuto()
    const start = { ...auto.start, speed: 0, dir: 0 }, now = poseAt(run.spans, start, ui.time)
    const seen = ui.show.cameras ? visibleTags(p, now) : []
    if (ui.show.tags) for (const t of f.tags) {
      const x = X(t.x), y = Y(t.y), on = seen.includes(t.id)
      if (on) { g.strokeStyle = '#7ee2a8'; g.globalAlpha = 0.55; g.lineWidth = 1; g.beginPath(); g.moveTo(X(now.x), Y(now.y)); g.lineTo(x, y); g.stroke(); g.globalAlpha = 1 }
      g.save(); g.translate(x, y); g.rotate(-t.yaw)
      g.fillStyle = on ? '#7ee2a8' : C.tag; g.fillRect(-1.5, -5.5, 3.5, 11); g.restore()
      if (k > 60) { g.fillStyle = on ? '#7ee2a8' : '#9fadb6'; g.font = '600 9.5px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(String(t.id), x + Math.cos(t.yaw) * 12, y - Math.sin(t.yaw) * 12) }
    }

    const box = (q: Pose, z: Size) => { g.save(); g.translate(X(q.x), Y(q.y)); g.rotate(-q.h); g.beginPath(); g.roundRect((-z.length * k) / 2, (-z.width * k) / 2, z.length * k, z.width * k, Math.min(6, z.length * k * 0.12)); g.restore() }
    const ghosts = getGhosts(), meetings = getMeetings()
    for (const h of ghosts) {
      g.strokeStyle = h.o.color; g.lineWidth = 2.5; g.globalAlpha = 0.8
      for (const q of h.run.spans) if (q.tr && !q.tr.spin) {
        g.beginPath()
        for (let i = 0; i < q.tr.n; i += 2) { const a = { x: q.tr.x[i], y: q.tr.y[i], h: 0 }, b = h.o.red ? flipPose(a, f) : a; if (i) g.lineTo(X(b.x), Y(b.y)); else g.moveTo(X(b.x), Y(b.y)) }
        g.stroke()
      }
      box(poseOf(h.run, h.auto.start, 0, h.o, f), h.o); g.lineWidth = 1.5; g.globalAlpha = 0.45; g.stroke(); g.globalAlpha = 1
    }

    // Paths: other routes faint, this route colored by speed
    const line = (tr: Trajectory) => { g.beginPath(); g.moveTo(X(tr.x[0]), Y(tr.y[0])); for (let i = 1; i < tr.n; i++) g.lineTo(X(tr.x[i]), Y(tr.y[i])) }
    const main = new Set(run.spans.map((q) => q.stepId))
    if (ui.show.routes) for (const r of getRoutes()) for (const q of r.run.spans) if (q.tr && (!main.has(q.stepId) || q.stepId === ui.step)) {
      line(q.tr); g.strokeStyle = '#8d9aa5'; g.globalAlpha = q.stepId === ui.step ? 0.95 : 0.45; g.lineWidth = 2; g.setLineDash([6, 6]); g.stroke(); g.setLineDash([]); g.globalAlpha = 1
    }
    const top = p.robot.topSpeed * p.robot.effort
    for (const q of run.spans) if (q.tr) {
      const tr = q.tr, on = q.stepId === ui.step
      if (on) { line(tr); g.strokeStyle = '#ffffff'; g.globalAlpha = 0.22; g.lineWidth = 11; g.stroke(); g.globalAlpha = 1 }
      if (ui.show.speed && !tr.spin) for (let i = 1; i < tr.n; i++) {
        g.strokeStyle = ramp(tr.v[i] / top); g.lineWidth = on ? 4 : 3; g.beginPath(); g.moveTo(X(tr.x[i - 1]), Y(tr.y[i - 1])); g.lineTo(X(tr.x[i]), Y(tr.y[i])); g.stroke()
      } else { line(tr); g.strokeStyle = C.path; g.lineWidth = on ? 4 : 3; g.stroke() }
      // Red where the bumpers would touch something
      g.strokeStyle = C.bad; g.lineWidth = 6
      for (let i = 1; i < tr.n; i++) if (hitDepth({ x: tr.x[i], y: tr.y[i], h: tr.h[i] }, p.robot, f) > 0.01) { g.beginPath(); g.moveTo(X(tr.x[i - 1]), Y(tr.y[i - 1])); g.lineTo(X(tr.x[i]), Y(tr.y[i])); g.stroke() }
    }

    const outline = (q: Pose, color: string, alpha: number, fill = false, turn = false) => {
      const l = p.robot.length * k, w = p.robot.width * k
      g.save(); g.translate(X(q.x), Y(q.y)); g.rotate(-q.h); g.globalAlpha = alpha
      g.beginPath(); g.roundRect(-l / 2, -w / 2, l, w, Math.min(6, l * 0.12))
      if (fill) { g.fillStyle = '#1d262cdd'; g.fill() }
      g.strokeStyle = color; g.lineWidth = fill ? 3 : 2; g.stroke()
      g.beginPath(); g.moveTo(l / 2 - 7, -5); g.lineTo(l / 2 - 1, 0); g.lineTo(l / 2 - 7, 5); g.stroke()
      if (turn) { const n = robotNose() * k; g.beginPath(); g.moveTo(l / 2, 0); g.lineTo(n, 0); g.stroke(); dot(g, n, 0, 5, color) }
      g.restore()
    }
    outline(auto.start, '#7ee2a8', ui.time > 0.02 ? 0.55 : 1, false, true)
    for (const q of allSteps(auto.steps)) if (q.type === 'drive') {
      const on = q.id === ui.step
      q.points.forEach((pt, i) => {
        const sel = pt.id === ui.point, end = i === q.points.length - 1
        if (pt.h !== null && (on || end)) outline(pt as Pose, C.point, on ? 0.95 : 0.35, false, on)
        if (on && pt.slack > 0 && sel) { g.strokeStyle = C.point; g.globalAlpha = 0.6; g.setLineDash([4, 4]); g.lineWidth = 1; g.beginPath(); g.arc(X(pt.x), Y(pt.y), pt.slack * k, 0, 7); g.stroke(); g.setLineDash([]); g.globalAlpha = 1 }
        if (pt.spot) { g.save(); g.translate(X(pt.x), Y(pt.y)); g.rotate(Math.PI / 4); g.fillStyle = C.point; g.fillRect(-5, -5, 10, 10); g.restore() } else dot(g, X(pt.x), Y(pt.y), on ? (end ? 6 : 8) : 4, end ? C.point : '#6fb1ff')
        if (on && !end && !pt.spot) { g.fillStyle = C.bg; g.font = '800 10px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(String(i + 1), X(pt.x), Y(pt.y) + 0.5) }
        if (sel) { g.strokeStyle = C.sel; g.lineWidth = 2; g.beginPath(); g.arc(X(pt.x), Y(pt.y), on && !end ? 11 : 9, 0, 7); g.stroke() }
      })
    }
    const d = selectedDrive(), q = d && selectedSpan(d)
    if (d && q) {
      for (const z of d.zones) if (!q.tr.spin) {
        g.strokeStyle = '#ff7ad9'; g.globalAlpha = 0.35; g.lineWidth = 14; g.lineCap = 'butt'; g.beginPath(); let on = false
        for (let i = 0; i < q.tr.n; i++) { const fr = q.tr.s[i] / q.tr.length; if (fr >= z.from && fr <= z.to) { if (on) g.lineTo(X(q.tr.x[i]), Y(q.tr.y[i])); else g.moveTo(X(q.tr.x[i]), Y(q.tr.y[i])); on = true } }
        g.stroke(); g.globalAlpha = 1; g.lineCap = 'round'
      }
      if (d.points.length && !q.tr.spin) {
        // A small plus on each stretch: pull it to add a waypoint.
        if (ui.tool === 'select' && !ui.pick) for (let i = 1; i < q.tr.anchors.length; i++) {
          const a = q.tr.anchors[i - 1], b = q.tr.anchors[i]
          if ((q.tr.s[b] - q.tr.s[a]) * k < 90) continue
          let m = a; while (q.tr.s[m] < (q.tr.s[a] + q.tr.s[b]) / 2) m++
          const x = X(q.tr.x[m]), y = Y(q.tr.y[m])
          dot(g, x, y, 7, C.bg); g.strokeStyle = '#c7d2da'; g.lineWidth = 1.5; g.beginPath(); g.arc(x, y, 7, 0, 7); g.moveTo(x - 3.5, y); g.lineTo(x + 3.5, y); g.moveTo(x, y - 3.5); g.lineTo(x, y + 3.5); g.stroke()
        }
        const hs = resolveHandles(q.from, q.run.startOut, q.run.points), pi = d.points.findIndex((x) => x.id === ui.point)
        const arm = (a: XY, h: XY) => { g.strokeStyle = '#c7d2da'; g.lineWidth = 1.2; g.beginPath(); g.moveTo(X(a.x), Y(a.y)); g.lineTo(X(a.x + h.x), Y(a.y + h.y)); g.stroke(); dot(g, X(a.x + h.x), Y(a.y + h.y), 4.5, '#c7d2da') }
        if (pi >= 0) { arm(d.points[pi], hs[pi].in); if (hs[pi + 1]) arm(d.points[pi], hs[pi + 1].out) }
        if (pi <= 0 && q.from.speed < 0.05) arm(q.from, hs[0].out)
      }
      if (d.aim) {
        const x = X(d.aim.x), y = Y(d.aim.y); g.strokeStyle = '#ff7ad9'; g.lineWidth = 2; g.beginPath(); g.arc(x, y, 8, 0, 7); g.moveTo(x - 12, y); g.lineTo(x + 12, y); g.moveTo(x, y - 12); g.lineTo(x, y + 12); g.stroke()
      }
    }
    for (const sp of run.spans) if (sp.tr) {
      const step = sp.drive
      for (const e of step?.events ?? []) {
        const a = p.actions.find((x) => x.id === e.action), color = a?.color ?? C.bad
        const t0 = timeAtFraction(sp.tr, e.at), m = sampleAt(sp.tr, t0)
        if (e.to !== null) {
          const t1 = timeAtFraction(sp.tr, e.to); g.strokeStyle = color; g.lineWidth = 3; g.beginPath()
          for (let i = 0; i <= 24; i++) { const z = sampleAt(sp.tr, t0 + ((t1 - t0) * i) / 24), ox = -Math.sin(z.dir) * 7, oy = -Math.cos(z.dir) * 7; if (i) g.lineTo(X(z.x) + ox, Y(z.y) + oy); else g.moveTo(X(z.x) + ox, Y(z.y) + oy) }
          g.stroke(); if (step!.id === ui.step) { const z = sampleAt(sp.tr, t1); dot(g, X(z.x), Y(z.y), 5, color) }
        }
        dot(g, X(m.x), Y(m.y), 7, color); g.fillStyle = '#0e1316'; g.font = '800 9px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText((a?.name ?? '?')[0], X(m.x), Y(m.y) + 0.5)
      }
    }
    const picking = ui.pick?.join
    if (picking) {
      for (const t of joinTargets(auto.steps, picking)) { const tr = pathOf(t.id); if (tr && !tr.spin) { line(tr); g.strokeStyle = '#ffd84d'; g.globalAlpha = 0.45; g.lineWidth = 12; g.stroke(); g.globalAlpha = 1 } }
      const n = mouse.current && nearestJoin(picking, mouse.current)
      if (n) { const q = sampleAt(n.tr, timeAtFraction(n.tr, n.at)); dot(g, X(q.x), Y(q.y), 7, '#ffd84d'); g.strokeStyle = C.sel; g.lineWidth = 2; g.stroke() }
    }
    for (const j of joins()) if (j.r.id !== picking) {
      const on = j.r.id === ui.step, x = X(j.at.x), y = Y(j.at.y), r = on ? 9 : 7
      g.fillStyle = '#ffd84d'; g.strokeStyle = on ? C.sel : C.bg; g.lineWidth = 2; g.beginPath(); g.moveTo(x, y - r); g.lineTo(x + r, y); g.lineTo(x, y + r); g.lineTo(x - r, y); g.closePath(); g.fill(); g.stroke()
      if (on) { g.font = '600 11px system-ui'; g.textAlign = 'left'; g.textBaseline = 'middle'; g.lineWidth = 3; g.strokeStyle = C.bg; g.strokeText('Rejoins here', x + 14, y); g.fillStyle = '#ffd84d'; g.fillText('Rejoins here', x + 14, y) }
    }
    if (ui.show.cameras) for (const cam of p.robot.cameras) {
      const cx = now.x + Math.cos(now.h) * cam.x - Math.sin(now.h) * cam.y, cy = now.y + Math.sin(now.h) * cam.x + Math.cos(now.h) * cam.y
      g.fillStyle = '#7ee2a8'; g.globalAlpha = 0.06; g.beginPath(); g.moveTo(X(cx), Y(cy)); g.arc(X(cx), Y(cy), cam.range * k, -(now.h + cam.yaw) - cam.fov / 2, -(now.h + cam.yaw) + cam.fov / 2); g.fill(); g.globalAlpha = 1
    }
    // Both robots at each closest call
    for (const c of meetings) for (const [q, z] of [[c.a, c.first?.o ?? p.robot], [c.b, c.second.o]] as [Pose, Size][]) {
      box(q, z); g.fillStyle = C.bad; g.globalAlpha = c.gap < 0.075 ? 0.3 : 0.14; g.fill()
      g.globalAlpha = 0.9; g.strokeStyle = C.bad; g.lineWidth = 1.5; g.setLineDash(c.gap < 0.075 ? [] : [4, 3]); g.stroke(); g.setLineDash([]); g.globalAlpha = 1
    }
    for (const h of ghosts) {
      const q = poseOf(h.run, h.auto.start, ui.time, h.o, f)
      box(q, h.o); g.fillStyle = '#1d262cdd'; g.fill(); g.strokeStyle = h.o.color; g.lineWidth = 3; g.stroke()
      g.beginPath(); const c = Math.cos(q.h), s2 = Math.sin(q.h), l = h.o.length / 2, r = 5 / k
      for (const [i, [a, b]] of [[l - r * 1.4, r], [l - r * 0.2, 0], [l - r * 1.4, -r]].entries()) { const x = X(q.x + c * a - s2 * b), y = Y(q.y + s2 * a + c * b); if (i) g.lineTo(x, y); else g.moveTo(x, y) }
      g.lineWidth = 2; g.stroke()
    }
    outline(now, '#ffffff', 1, true)
    const trail = (n: number, at: (i: number) => XY | null, width: number, alpha: number) => {
      g.strokeStyle = C.real; g.lineWidth = width; g.globalAlpha = alpha; g.beginPath()
      // A jump is the robot correcting where it thinks it is, not a drive.
      for (let i = 0, was: XY | null = null; i < n; i++) { const q = at(i); if (q) { if (was && Math.hypot(q.x - was.x, q.y - was.y) < 0.5) g.lineTo(X(q.x), Y(q.y)); else g.moveTo(X(q.x), Y(q.y)) } was = q }
      g.stroke(); g.globalAlpha = 1
    }
    const real = (q: Pose, to: XY | null) => {
      if (to) { g.strokeStyle = C.real; g.lineWidth = 1.5; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(X(q.x), Y(q.y)); g.lineTo(X(to.x), Y(to.y)); g.stroke(); g.setLineDash([]); dot(g, X(to.x), Y(to.y), 3, C.real) }
      outline(q, C.real, 1, true)
    }
    const rep = ui.replay, link = ui.link?.phase === 'on' ? ui.link : null
    if (rep) {
      trail(rep.t.length, (i) => ({ x: rep.x[i], y: rep.y[i] }), 3, 0.9)
      rep.tagOk.forEach((ok, i) => { if (ok !== null) dot(g, X(rep.tagX[i]!), Y(rep.tagY[i]!), ok ? 1.5 : 3, ok ? '#7ee2a8' : C.bad) })
      real(replayPose(rep, ui.time), rowAt(rep, ui.time) < rep.t.length - 1 ? aimedAt(rep, ui.time) : null)
    } else if (link?.live) {
      trail(link.trail.length, (i) => link.trail[i], 2, 0.5)
      const { pose, to, look, lookAge, lookOk } = link.live
      if (look && lookAge < 0.5) dot(g, X(look.x), Y(look.y), 4, lookOk ? '#7ee2a8' : C.bad)
      real(pose, to)
    }
    for (const h of ghosts) {
      const q = poseOf(h.run, h.auto.start, ui.time, h.o, f), r = (Math.hypot(h.o.length, h.o.width) / 2) * k + 2, above = Y(q.y) - r - 14 > Y(f.width) && q.y >= now.y
      const y = Y(q.y) + (above ? -r : r)
      g.font = '600 11px system-ui'; g.textAlign = 'center'; g.textBaseline = above ? 'bottom' : 'top'
      g.lineWidth = 3; g.strokeStyle = C.bg; g.strokeText(h.name, X(q.x), y); g.fillStyle = h.o.color; g.fillText(h.name, X(q.x), y)
    }

    const dr = drag.current
    if (dr?.box && !dr.hit) {
      g.strokeStyle = C.sel; g.lineWidth = 1.5
      if (ui.tool === 'drive' && !ui.pick) { g.beginPath(); g.moveTo(X(dr.from.x), Y(dr.from.y)); g.lineTo(X(dr.box.x), Y(dr.box.y)); g.stroke(); outline({ ...dr.from, h: snap(Math.atan2(dr.box.y - dr.from.y, dr.box.x - dr.from.x), true) }, C.point, 0.9) } else { g.setLineDash([5, 4]); g.strokeRect(X(Math.min(dr.from.x, dr.box.x)), Y(Math.max(dr.from.y, dr.box.y)), Math.abs(dr.from.x - dr.box.x) * k, Math.abs(dr.from.y - dr.box.y) * k); g.setLineDash([]) }
    } else if (ui.tool === 'drive' && !ui.pick && mouse.current && !dr) { g.globalAlpha = 0.5; dot(g, X(mouse.current.x), Y(mouse.current.y), 6, C.point); g.globalAlpha = 1 }
    if (ui.pick?.more && mouse.current && !dr) { g.globalAlpha = 0.6; dot(g, X(mouse.current.x), Y(mouse.current.y), 7, '#6fb1ff'); g.globalAlpha = 1 }
    if (mouse.current) { g.fillStyle = '#8796a1'; g.font = '11px ui-monospace, Menlo, monospace'; g.textAlign = 'left'; g.textBaseline = 'alphabetic'; g.fillText(`${mouse.current.x.toFixed(2)}, ${mouse.current.y.toFixed(2)} m`, 14, H - 10) }
  }

  useEffect(() => { if (view.v === view.fitted) view.v = null }, [s.ui.live])
  useEffect(draw)
  useEffect(() => {
    const c = ref.current!, ro = new ResizeObserver(() => { view.v = null; draw() })
    ro.observe(c); c.addEventListener('wheel', wheel, { passive: false })
    return () => { ro.disconnect(); c.removeEventListener('wheel', wheel) }
  }, [])
  void s
  return <canvas ref={ref} className="field" aria-label="Field map" onPointerDown={down} onPointerMove={move} onPointerUp={up} onPointerLeave={() => { mouse.current = null; draw() }} onContextMenu={(e) => e.preventDefault()} />
}

const round = (v: number) => Math.round(v * 1000) / 1000
function dot(g: CanvasRenderingContext2D, x: number, y: number, r: number, c: string) { g.fillStyle = c; g.beginPath(); g.arc(x, y, r, 0, 7); g.fill() }
