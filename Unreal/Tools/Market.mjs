// Compare unrecorded Market runs. Count active work with the time it took.
// Overlapping and nested clocks are reported separately and never added.
import assert from 'node:assert/strict'
import fs from 'node:fs'

const files = process.argv.slice(2)
assert(files.length, 'Pass one or more Stress.log or PackageStress.log files')
const mean = (rows, key) => rows.reduce((sum, r) => sum + r[key], 0) / rows.length
const fixed = x => x.toFixed(2)
const groups = new Map()
for (const file of files) {
  const log = fs.readFileSync(file, 'utf8')
  const rows = new Map()
  for (const [,kind,index,fields] of log.matchAll(/Market (sample|phases) end=(\d+) ([^\r\n]+)/g)) {
    const row = rows.get(+index) ?? {frame: +index}
    assert(!row[kind], 'Duplicate ' + kind + ' at frame ' + index)
    row[kind] = true
    for (const field of fields.trim().split(/\s+/)) {
      const [key,value] = field.split('=')
      assert(Number.isFinite(Number(value)), 'Invalid field ' + field)
      row[key] = Number(value)
    }
    rows.set(row.frame, row)
  }
  const frames = [...rows.values()].sort((a,b) => a.frame - b.frame)
  assert.equal(frames.length,132,'Need a complete 132-frame collapse in ' + file)
  for (const [i,r] of frames.entries()) {
    assert(r.frame === i+229 && r.sample && r.phases, 'Missing frame data at ' + (i+229))
    for (const key of ['wall','solve','collect','skin','slide','contact','mesh','proxies','points','spans']) {
      assert(r[key] >= 0, 'Missing or invalid ' + key + ' at frame ' + r.frame)
    }
  }
  const sorted = frames.toSorted((a,b) => a.wall - b.wall)
  // Older recordings include the scene publication inside contact.
  // Never count its new clock as additional work on the same thread.
  if (frames.some(r => 'proxy' in r)) {
    assert(frames.every(r => r.proxy >= 0 && r.proxy <= r.contact + .0001),
      'Missing or inconsistent scene publication time in ' + file)
    const slow = sorted.slice(-Math.ceil(.05*frames.length))
    console.log(file, 'scene publication inside contact, mean '+fixed(mean(frames,'proxy'))+
      ' ms, mean on slowest 5% of frames '+fixed(mean(slow,'proxy'))+' ms')
  }
  const p95 = sorted[Math.ceil(sorted.length * .95)-1].wall
  const peak = sorted.at(-1)
  const report = log.match(/Street failure 132 frames ([\d.]+) fps, median [\d.]+ ms, p95 ([\d.]+) ms, p99 [\d.]+ ms, worst ([\d.]+) ms/)
  const fps = 1000 / mean(frames, 'wall')
  assert(report && [fps,p95,peak.wall].every((v,i) => Math.abs(v-report[i+1]) < .006), 'Frame samples disagree with runtime report')
  console.log(file, fixed(fps)+' FPS, p95 '+fixed(p95)+' ms, '+frames.reduce((n,r) => n+r.spans,0)+' broken spans')
  // Use the physical release event. An expensive dry frame can cost
  // more than a wet one. The first fluid update comes after release.
  const release = log.match(/(?:\[\s*(\d+)\]LogTemp: Display: )?Water released at /)
  if (release?.[1]) console.log('First release at frame '+release[1])
  const group = release ? 'Water released' : 'No release recorded'
  if (!groups.has(group)) groups.set(group, [])
  groups.get(group).push(p95)
  console.log('Mean ms      wall  solve collect   skin  slide contact   mesh  proxies   points')
  for (const [name,set] of [['All',frames],['Late',frames.slice(-40)],['Slow 5%',sorted.slice(-Math.ceil(.05*frames.length))],['Frame '+peak.frame,[peak]]]) {
    const times = ['wall','solve','collect','skin','slide','contact','mesh'].map(k => fixed(mean(set,k)).padStart(7))
    const counts = ['proxies','points'].map(k => Math.round(mean(set,k)).toString().padStart(9))
    console.log(name.padEnd(10)+times.join('')+counts.join(''))
  }
}
// Give each run one vote, regardless of how early the water arrived.
for (const [group, values] of groups) {
  values.sort((a,b) => a-b)
  const n = values.length
  const median = (values[Math.floor((n-1)/2)]+values[Math.floor(n/2)])/2
  console.log(group+', '+n+(n===1?' run':' runs')+', median run p95 '+fixed(median)+' ms')
}
