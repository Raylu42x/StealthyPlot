// Talks to the robot project folder on disk. Chromium browsers can read and
// write a folder the user picks; elsewhere, everything comes as a zip.
import { generateActions, generateCameras, generateSensors } from './core/codegen.ts'
import { addStubs, functionsTemplate, scanProject, type Found } from './core/scan.ts'
import { forRobot } from './core/flow.ts'
import type { FunctionRef, Project } from './core/types.ts'

import renames from '../../robot/library/wpilib/to-2027.json'

const sources = import.meta.glob('../../robot/library/**/*.java', { query: '?raw', import: 'default', eager: true }) as Record<string, string>

export interface Link { name: string; root: FileSystemDirectoryHandle }
let link: Link | null = null
export const getLink = () => link
export const canLink = () => 'showDirectoryPicker' in window

const GENERATED = '// Written by StealthyPlot.'
const DEPLOY = 'src/main/deploy/stealthyplot/project.json'
const javaDir = (p: Project) => `src/main/java/${p.robot.teamPackage.replace(/\./g, '/')}`

export const robotJson = (p: Project) => JSON.stringify(forRobot(p), null, 1)

export const to2027 = (text: string) => (renames as [string, string][]).reduce((s, [a, b]) => s.replaceAll(a, b), text)

export function libraryFiles(p: Project): [string, string][] {
  return Object.entries(sources).flatMap(([path, text]): [string, string][] => {
    const f = path.split('/').pop()!
    if (path.includes('/core/')) return [[`src/main/java/stealthyplot/core/${f}`, text]]
    return [[`src/main/java/stealthyplot/${f}`, p.robot.wpilibYear === 2027 ? to2027(text) : text]]
  })
}
export function neededFunctions(p: Project): FunctionRef[] {
  return [...p.actions, ...p.conditions].flatMap((a) => (a.kind === 'function' && a.fn ? [a.fn] : []))
}
/** Every file to write. AutoFunctions.java keeps whatever is already in it. */
export function buildFiles(p: Project, existing: string | null): { files: [string, string][]; added: string[] } {
  const base = existing ?? functionsTemplate(p.robot.teamPackage, p.robot.wpilibYear)
  const stubs = addStubs(base, neededFunctions(p))
  const files: [string, string][] = [...libraryFiles(p), [DEPLOY, robotJson(p)], [`${javaDir(p)}/PlotActions.java`, generateActions(p)], [`${javaDir(p)}/PlotSensors.java`, generateSensors(p)], [`${javaDir(p)}/PlotCameras.java`, generateCameras(p)]]
  if (stubs.text !== existing) files.push([`${javaDir(p)}/AutoFunctions.java`, stubs.text])
  return { files, added: stubs.added }
}

// Remember the folder between visits
const db = () => new Promise<IDBDatabase>((ok, no) => { const r = indexedDB.open('stealthyplot', 1); r.onupgradeneeded = () => r.result.createObjectStore('kv'); r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error) })
const kv = async (mode: IDBTransactionMode, fn: (s: IDBObjectStore) => IDBRequest) => { const d = await db(); return new Promise<any>((ok, no) => { const r = fn(d.transaction('kv', mode).objectStore('kv')); r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error) }) }
export const rememberedFolder = async (): Promise<FileSystemDirectoryHandle | null> => { try { return (await kv('readonly', (s) => s.get('folder'))) ?? null } catch { return null } }

export async function connect(known?: FileSystemDirectoryHandle): Promise<Link> {
  const w = window as any
  const root: FileSystemDirectoryHandle = known ?? await w.showDirectoryPicker({ id: 'robot', mode: 'readwrite' })
  if (known && (await (known as any).requestPermission({ mode: 'readwrite' })) !== 'granted') throw new Error('The browser did not allow access to that folder.')
  try { await root.getFileHandle('build.gradle') } catch { throw new Error(`"${root.name}" has no build.gradle. Pick the main folder of your robot project.`) }
  link = { name: root.name, root }
  try { await kv('readwrite', (s) => s.put(root, 'folder')) } catch { /* only costs a re-pick next time */ }
  return link
}
async function read(root: FileSystemDirectoryHandle, path: string): Promise<string | null> {
  try {
    const parts = path.split('/'); let d = root
    for (const x of parts.slice(0, -1)) d = await d.getDirectoryHandle(x)
    return await (await (await d.getFileHandle(parts[parts.length - 1])).getFile()).text()
  } catch (e) { if ((e as DOMException).name === 'NotFoundError') return null; throw e }
}
async function write(root: FileSystemDirectoryHandle, path: string, text: string) {
  const parts = path.split('/'); let d = root
  for (const x of parts.slice(0, -1)) d = await d.getDirectoryHandle(x, { create: true })
  const w = await (await d.getFileHandle(parts[parts.length - 1], { create: true })).createWritable()
  await w.write(text); await w.close()
}
export async function scanLinked(p: Project): Promise<Found[]> {
  if (!link) return []
  const files = new Map<string, string>()
  const walk = async (d: FileSystemDirectoryHandle, at: string) => {
    for await (const [name, h] of (d as any).entries()) {
      if (h.kind === 'directory') { if (name !== 'stealthyplot') await walk(h, at + name + '/') } else if (name.endsWith('.java')) files.set(at + name, await (await h.getFile()).text())
    }
  }
  let d = link.root
  for (const x of ['src', 'main', 'java']) d = await d.getDirectoryHandle(x)
  await walk(d, '')
  return scanProject(files, p.robot.teamPackage)
}
export const readLinkedProject = () => (link ? read(link.root, DEPLOY) : Promise.resolve(null))
export async function send(p: Project): Promise<{ count: number; added: string[]; needsPhoton: boolean }> {
  if (!link) throw new Error('Pick your robot project first.')
  for (const f of ['PlotActions.java', 'PlotSensors.java', 'PlotCameras.java']) {
    const old = await read(link.root, `${javaDir(p)}/${f}`)
    if (old && !old.startsWith(GENERATED)) throw new Error(`${f} already exists and StealthyPlot did not write it. Rename yours first.`)
  }
  const { files, added } = buildFiles(p, await read(link.root, `${javaDir(p)}/AutoFunctions.java`))
  for (const [path, text] of files) await write(link.root, path, text)
  const photon = p.robot.cameras.some((c) => c.kind === 'photonvision')
  return { count: files.length, added, needsPhoton: photon && !(await read(link.root, 'vendordeps/photonlib.json')) }
}

export function download(name: string, data: BlobPart, type = 'application/json') {
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([data], { type })); a.download = name; a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 5000)
}
/** Plain uncompressed zip. */
export function zip(files: [string, string][]): Uint8Array<ArrayBuffer> {
  const enc = new TextEncoder(), table = Array.from({ length: 256 }, (_, n) => { for (let k = 0; k < 8; k++) n = n & 1 ? 0xedb88320 ^ (n >>> 1) : n >>> 1; return n >>> 0 })
  const crc = (b: Uint8Array) => { let c = 0xffffffff; for (const x of b) c = table[(c ^ x) & 255] ^ (c >>> 8); return (c ^ 0xffffffff) >>> 0 }
  const parts: Uint8Array[] = [], dir: Uint8Array[] = []; let at = 0
  const rec = (sig: number, f: [number, number][]) => { const b = new Uint8Array(4 + f.reduce((a, [s]) => a + s, 0)), v = new DataView(b.buffer); v.setUint32(0, sig, true); let o = 4; for (const [s, x] of f) { if (s === 2) v.setUint16(o, x, true); else v.setUint32(o, x, true); o += s } return b }
  for (const [name, text] of files) {
    const n = enc.encode(name), d = enc.encode(text), c = crc(d)
    const common: [number, number][] = [[2, 20], [2, 0x800], [2, 0], [2, 0], [2, 0x21], [4, c], [4, d.length], [4, d.length], [2, n.length], [2, 0]]
    dir.push(rec(0x02014b50, [[2, 20], ...common, [2, 0], [2, 0], [2, 0], [4, 0], [4, at]]), n)
    const h = rec(0x04034b50, common); parts.push(h, n, d); at += h.length + n.length + d.length
  }
  const dl = dir.reduce((a, b) => a + b.length, 0)
  const all = [...parts, ...dir, rec(0x06054b50, [[2, 0], [2, 0], [2, files.length], [2, files.length], [4, dl], [4, at], [2, 0]])]
  const out = new Uint8Array(all.reduce((a, b) => a + b.length, 0)); let o = 0
  for (const b of all) { out.set(b, o); o += b.length }
  return out
}
