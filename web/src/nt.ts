// A small NetworkTables 4 client that only listens. The protocol is described in WPILib's
// ntcore/doc/networktables4.adoc: JSON text frames for control, MessagePack binary frames for values.

/** Every MessagePack value in a frame, one after another. */
export function decode(b: Uint8Array): unknown[] {
  const v = new DataView(b.buffer, b.byteOffset, b.byteLength), out: unknown[] = []
  let i = 0
  const text = (n: number) => { const s = new TextDecoder().decode(b.subarray(i, i + n)); i += n; if (i > b.length) throw new Error('short frame'); return s }
  const uint = (n: 1 | 2 | 4 | 8) => { const x = n === 1 ? v.getUint8(i) : n === 2 ? v.getUint16(i) : n === 4 ? v.getUint32(i) : Number(v.getBigUint64(i)); i += n; return x }
  const list = (n: number): unknown[] => { const l: unknown[] = []; for (let k = 0; k < n; k++) l.push(value()); return l }
  const map = (n: number) => { const o: Record<string, unknown> = {}; for (let k = 0; k < n; k++) { const key = String(value()); o[key] = value() } return o }
  const raw = (n: number) => { const x = b.slice(i, i + n); i += n; return x }
  function value(): unknown {
    const c = uint(1)
    if (c < 0x80) return c
    if (c < 0x90) return map(c & 15)
    if (c < 0xa0) return list(c & 15)
    if (c < 0xc0) return text(c & 31)
    if (c >= 0xe0) return c - 256
    switch (c) {
      case 0xc0: return null
      case 0xc2: return false
      case 0xc3: return true
      case 0xc4: return raw(uint(1))
      case 0xc5: return raw(uint(2))
      case 0xc6: return raw(uint(4))
      case 0xca: { const x = v.getFloat32(i); i += 4; return x }
      case 0xcb: { const x = v.getFloat64(i); i += 8; return x }
      case 0xcc: return uint(1)
      case 0xcd: return uint(2)
      case 0xce: return uint(4)
      case 0xcf: return uint(8)
      case 0xd0: { const x = v.getInt8(i); i += 1; return x }
      case 0xd1: { const x = v.getInt16(i); i += 2; return x }
      case 0xd2: { const x = v.getInt32(i); i += 4; return x }
      case 0xd3: { const x = Number(v.getBigInt64(i)); i += 8; return x }
      case 0xd9: return text(uint(1))
      case 0xda: return text(uint(2))
      case 0xdb: return text(uint(4))
      case 0xdc: return list(uint(2))
      case 0xdd: return list(uint(4))
      case 0xde: return map(uint(2))
      case 0xdf: return map(uint(4))
      default: throw new Error(`unknown MessagePack type ${c}`)
    }
  }
  while (i < b.length) out.push(value())
  return out
}

/** Where a robot might answer. Takes a team number, an address, or "localhost" for a simulated robot. */
export function hostsFor(who: string): string[] {
  const t = who.trim().replace(/^\w+:\/\//, '').replace(/[/:].*$/, '')
  if (!/^\d{1,5}$/.test(t)) return t ? [t] : []
  const n = +t
  // Radio or Ethernet, then the robot's name, then a USB cable to a roboRIO.
  return [`10.${Math.floor(n / 100)}.${n % 100}.2`, `roborio-${n}-frc.local`, 'robot.local', '172.22.11.2']
}

export interface Listener { open(host: string): void; close(): void; value(topic: string, v: unknown): void }
const PORT = 5810, PING = 1000, SILENT = 3500, TRY = 4000

/** Stays connected to whichever address answers first, and keeps trying until stopped. */
export class NtClient {
  private sockets = new Set<WebSocket>()
  private live: WebSocket | null = null
  private topics = new Map<number, string>()
  private wanted = new Map<string, number>()
  private uid = 1
  private heard = 0
  private timers = new Set<ReturnType<typeof setTimeout>>()
  private beat: ReturnType<typeof setInterval> | undefined
  private stopped = false
  private hosts: string[]
  private on: Listener
  private port: number
  constructor(hosts: string[], on: Listener, port = PORT) { this.hosts = hosts; this.on = on; this.port = port; this.look() }

  private later(f: () => void, ms: number) { const t = setTimeout(() => { this.timers.delete(t); if (!this.stopped) f() }, ms); this.timers.add(t) }

  private look() {
    let left = this.hosts.length
    for (const host of this.hosts) {
      let ws: WebSocket
      const gone = () => { if (!this.sockets.delete(ws)) return; if (ws === this.live) { this.live = null; clearInterval(this.beat); this.on.close(); if (!this.stopped) this.later(() => this.look(), 500) } else if (--left === 0 && !this.live && !this.stopped) this.later(() => this.look(), 1000) }
      ws = new WebSocket(`ws://${host}:${this.port}/nt/StealthyPlot`, ['v4.1.networktables.first.wpi.edu', 'networktables.first.wpi.edu'])
      ws.binaryType = 'arraybuffer'
      this.sockets.add(ws)
      ws.onopen = () => {
        if (this.live || this.stopped) { ws.close(); return }
        this.live = ws
        for (const o of [...this.sockets]) if (o !== ws) { this.sockets.delete(o); o.close() }
        this.topics.clear()
        this.heard = Date.now()
        this.on.open(host)
        this.ping()
        this.beat = setInterval(() => { if (Date.now() - this.heard > SILENT) { ws.close(); gone() } else this.ping() }, PING)
        if (this.wanted.size) this.send([...this.wanted].map(([topic, subuid]) => this.sub(topic, subuid)))
      }
      ws.onmessage = (e) => { if (ws === this.live) this.take(e.data) }
      ws.onclose = gone
      // An address that doesn't exist can take minutes to say so.
      this.later(() => { if (ws.readyState === 0) { ws.close(); gone() } }, TRY)
    }
  }
  private take(data: string | ArrayBuffer) {
    this.heard = Date.now()
    try {
      if (typeof data === 'string') {
        for (const m of JSON.parse(data)) {
          if (m?.method === 'announce') this.topics.set(m.params.id, m.params.name)
          else if (m?.method === 'unannounce') this.topics.delete(m.params.id)
        }
      } else for (const m of decode(new Uint8Array(data))) {
        if (!Array.isArray(m) || m[0] === -1) continue
        const topic = this.topics.get(m[0] as number)
        if (topic !== undefined) this.on.value(topic, m[3])
      }
    } catch (e) { console.warn('Unreadable message from the robot', e) }
  }
  private send(o: unknown) { if (this.live?.readyState === 1) this.live.send(JSON.stringify(o)) }
  /** Asks for the time, only to hear whether the robot is still there. */
  private ping() {
    const b = new Uint8Array([0x94, 0xff, 0, 2, 0xcf, 0, 0, 0, 0, 0, 0, 0, 0])
    new DataView(b.buffer).setBigUint64(5, BigInt(Math.round(performance.now() * 1000)))
    if (this.live?.readyState === 1) this.live.send(b)
  }
  private sub(topic: string, subuid: number) { return { method: 'subscribe', params: { topics: [topic], subuid, options: { periodic: 0.05 } } } }

  want(topic: string) { if (this.wanted.has(topic)) return; const id = this.uid++; this.wanted.set(topic, id); this.send([this.sub(topic, id)]) }
  drop(topic: string) { const id = this.wanted.get(topic); if (id === undefined) return; this.wanted.delete(topic); this.send([{ method: 'unsubscribe', params: { subuid: id } }]) }
  stop() { this.stopped = true; clearInterval(this.beat); for (const t of this.timers) clearTimeout(t); for (const w of [...this.sockets]) { this.sockets.delete(w); w.close() } this.live = null }
}
