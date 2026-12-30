// Writes a project's robot files into a folder, the same way the planner's Send to robot does.
// node robot/tools/export.mjs <robot project folder> [project.json] [2026|2027]
import { mkdirSync, readFileSync, writeFileSync, existsSync } from 'node:fs'
import { dirname, join, resolve } from 'node:path'
import { createRequire } from 'node:module'
import { pathToFileURL } from 'node:url'

const web = resolve(import.meta.dirname, '../../web')
const { createServer } = await import(pathToFileURL(createRequire(join(web, 'package.json')).resolve('vite')).href)
const [, , out, file, year] = process.argv
if (!out) throw new Error('Give the robot project folder.')
const vite = await createServer({ root: web, configFile: join(web, 'vite.config.ts'), server: { middlewareMode: true }, logLevel: 'error' })
try {
  const robot = await vite.ssrLoadModule('/src/robot.ts'), field = await vite.ssrLoadModule('/src/core/field.ts'), gen = await vite.ssrLoadModule('/src/core/codegen.ts')
  const p = file ? JSON.parse(readFileSync(file, 'utf8')) : field.sampleProject()
  if (year) p.robot.wpilibYear = +year
  const own = join(out, 'src/main/java', p.robot.teamPackage.replaceAll('.', '/'), 'AutoFunctions.java')
  const { files, added } = robot.buildFiles(p, existsSync(own) ? readFileSync(own, 'utf8') : null)
  for (const [path, text] of files) { mkdirSync(dirname(join(out, path)), { recursive: true }); writeFileSync(join(out, path), text) }
  writeFileSync(join(out, 'stealthyplot-setup.txt'), gen.setupSnippet(p))
  console.log(`${files.length} files written. New functions: ${added.join(', ') || 'none'}`)
} finally { await vite.close() }
