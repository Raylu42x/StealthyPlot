// Finds functions in the robot project that can become blocks.
//   Command foo()  -> an action that runs until the command ends
//   void foo()     -> an action that runs once
//   boolean foo()  -> a question for decisions
import type { Arg, FunctionRef, Param } from './types.ts'

export interface Found { ref: FunctionRef; name: string; where: string; about: string; args: Arg[] }

/** Blanks out comments and strings so braces and keywords inside them don't count. */
function strip(src: string): string {
  return src.replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*|"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'/g, (m) => m.replace(/[^\n]/g, ' '))
}
export const title = (id: string) => { const s = id.replace(/([a-z0-9])([A-Z])/g, '$1 $2').replace(/_/g, ' ').toLowerCase(); return s[0].toUpperCase() + s.slice(1) }

const TYPES: Record<string, Param['type']> = { double: 'number', float: 'number', int: 'int', long: 'int', boolean: 'boolean', String: 'text' }

/** Public methods of the file's top-level class whose inputs are all simple values. */
export function methodsOf(src: string): { name: string; returns: FunctionRef['returns']; params: Param[]; about: string }[] {
  const code = strip(src), out: ReturnType<typeof methodsOf> = []
  const depth = new Int16Array(code.length + 1)
  for (let i = 0, d = 0; i < code.length; i++) { if (code[i] === '}') d--; depth[i] = d; if (code[i] === '{') d++ }
  const re = /\bpublic\s+(?:final\s+)?(Command|void|boolean)\s+([A-Za-z_]\w*)\s*\(([^()]*)\)\s*(?:throws [\w., ]+)?\{/g
  for (let m; (m = re.exec(code));) {
    if (depth[m.index] !== 1) continue
    const before = code.slice(0, m.index)
    if (/@Override\s*$/.test(before)) continue
    const params: Param[] = []
    let ok = true
    for (const raw of m[3].split(',').map((s) => s.trim()).filter(Boolean)) {
      const [type, name] = raw.replace(/^final\s+/, '').split(/\s+/)
      if (TYPES[type] && name) params.push({ name, type: TYPES[type], java: type }); else ok = false
    }
    if (!ok || m[2] === 'periodic' || m[2] === 'simulationPeriodic') continue
    const doc = /\/\*\*((?:(?!\*\/)[\s\S])*)\*\/\s*(?:@\w+(?:\([^)]*\))?\s*)*$/.exec(src.slice(0, m.index))
    const about = doc ? doc[1].split('\n').map((l) => l.replace(/^\s*\*?\s?/, '').trim()).filter((l) => l && !l.startsWith('@')).join(' ').split(/(?<=\.)\s/)[0] : ''
    out.push({ name: m[2], returns: m[1] === 'Command' ? 'command' : m[1] === 'void' ? 'void' : 'boolean', params, about })
  }
  return out
}

/** files: path -> text for every .java file under src/main/java. */
export function scanProject(files: Map<string, string>, pkg: string): Found[] {
  const dir = pkg.replace(/\./g, '/') + '/'
  const get = (name: string) => [...files].find(([k]) => k.endsWith('/' + name) || k === name)?.[1]
  const out: Found[] = []
  const add = (prefix: string, where: string, src: string) => {
    for (const m of methodsOf(src)) out.push({
      ref: { call: `${prefix}.${m.name}`, returns: m.returns, params: m.params }, where, about: m.about,
      name: prefix === 'functions' ? title(m.name) : `${title(prefix.replace(/^robot\./, ''))}: ${title(m.name).toLowerCase()}`,
      args: m.params.map((p) => (p.type === 'boolean' ? false : p.type === 'text' ? '' : 0)),
    })
  }
  const own = files.get(dir + 'AutoFunctions.java') ?? get('AutoFunctions.java')
  if (own) add('functions', 'AutoFunctions.java', own)
  const rc = files.get(dir + 'RobotContainer.java') ?? get('RobotContainer.java')
  if (rc) {
    const code = strip(rc), re = /^[ \t]*((?:public|protected|private|final|static)\s+)*([A-Z]\w*)\s+(\w+)\s*(?:=|;)/gm
    for (let m; (m = re.exec(code));) {
      const src = get(m[2] + '.java')
      // Private fields can't be reached from the generated file.
      if (src && !/\bprivate\b/.test(m[0]) && /\b(?:extends\s+SubsystemBase|implements\s+[\w, .]*Subsystem)\b/.test(strip(src))) add(`robot.${m[3]}`, `${m[2]}.java`, src)
    }
  }
  return out
}

export const functionsTemplate = (pkg: string, year: 2026 | 2027) => {
  const c = year === 2027 ? 'org.wpilib.command2' : 'edu.wpi.first.wpilibj2.command'
  return `package ${pkg};

import ${c}.Command;
import ${c}.Commands;

/**
 * Every public function here becomes a block in StealthyPlot.
 *
 *   public Command shoot()          an action, runs until the command ends
 *   public void feed()              an action, runs once
 *   public boolean hasFuel()        a Yes/No question for decisions
 *   public Command spin(double rps) inputs show up as boxes on the block
 *
 * Call the functions you already have, for example: return robot.shooter.shoot();
 * StealthyPlot only ever adds empty functions to this file. It never changes yours.
 */
public class AutoFunctions {
    private final RobotContainer robot;

    public AutoFunctions(RobotContainer robot) {
        this.robot = robot;
    }
}
`
}

/** Adds an empty function for each block that needs one. Existing text is left exactly as it was. */
export function addStubs(src: string, needed: FunctionRef[]): { text: string; added: string[] } {
  const code = strip(src), have = new Set([...code.matchAll(/\b(\w+)\s*\([^()]*\)\s*(?:throws [\w., ]+)?\{/g)].map((m) => m[1]))
  const added: string[] = []
  let stubs = ''
  for (const f of needed) {
    const name = f.call.replace(/^functions\./, '')
    if (!f.call.startsWith('functions.') || have.has(name)) continue
    have.add(name); added.push(name)
    const params = f.params.map((p) => `${p.java} ${p.name}`).join(', ')
    stubs += f.returns === 'command' ? `\n    public Command ${name}(${params}) {\n        return Commands.none(); // TODO: call your subsystem here\n    }\n`
      : f.returns === 'void' ? `\n    public void ${name}(${params}) {\n        // TODO: call your subsystem here\n    }\n`
      : `\n    public boolean ${name}(${params}) {\n        return false; // TODO: read your sensor here\n    }\n`
  }
  const end = code.lastIndexOf('}')
  if (!stubs || end < 0) return { text: src, added: [] }
  return { text: src.slice(0, end) + stubs + src.slice(end), added }
}
