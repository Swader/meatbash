// Check the published wrist against its intended contact in a Masonry replay.
import assert from 'node:assert/strict'
import fs from 'node:fs'

// FVector compact output omits zero components.
const point = s => [...'XYZ'].map(axis => {
  const field = s.match(new RegExp(axis + '=([^, )]+)'))
  const value = Number(field?.[1] ?? 0)
  assert(Number.isFinite(value), s)
  return value
})
const files = process.argv.slice(2)
assert(files.length, 'Pass one or more Masonry logs')
for (const file of files) {
  const log = fs.readFileSync(file, 'utf8')
  // Each attack publishes its own shape immediately before the arc.
  // A rival can be loaded on the same tick, with a different diameter.
  const hits = log.matchAll(/Stroke shape (\S+) \w+ contact 1 pressure [^\r\n]*? wrist ([\d.]+)[^\r\n]*\r?\n[^\r\n]*?Strike arc \1 loaded 1 shoulder V\([^)]+\) wrist (V\([^)]+\)) contact (V\([^)]+\))/g)
  let worst = 0, count = 0, at
  for (const [,time,diameter,arm,target] of hits) {
    const tip = point(target), width = Number(diameter)
    assert(width > 0, 'Missing wrist diameter at ' + time)
    const gap = Math.hypot(...point(arm).map((v,i) => v - tip[i]))
    if (gap / width > worst) { worst = gap / width; at = time }
    count++
  }
  // Stroke shape also logs recovery after the active swing has ended.
  assert(count && count === (log.match(/Strike arc \S+ loaded 1 /g) ?? []).length, 'Missing wrist samples')
  console.log(file, count, 'loaded poses, worst distance', worst.toFixed(3), 'wrist diameters at', at)
  // Allow the rest of the palm between the neck ring and the impact.
  assert(worst < 2, 'The loaded wrist moved two full diameters away from its contact')
}
