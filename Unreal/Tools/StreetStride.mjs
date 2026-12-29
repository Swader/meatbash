// Compare the first supporting diagonal in the giant street replay.
// Track the actual road receiver. A ground ray alone includes swinging heels.
import assert from 'node:assert/strict'
import fs from 'node:fs'

const files = process.argv.slice(2).filter(arg => arg !== '--soles')
assert(files.length, 'Pass one or more Titan logs')
const point = s => [...'XYZ'].map(axis => Number(s.match(new RegExp(axis + '=([^, )]+)'))?.[1] ?? 0))
const diff = (a,b) => a.map((v,i) => v - b[i])
const length = a => Math.hypot(...a)
const fixed = x => x.toFixed(2)
for (const file of files) {
  const log = fs.readFileSync(file, 'utf8')
  // The supporting diagonal alone can miss a jump on a free forefoot.
  // Read every ankle in the street sequence. The street datum here is
  // z=0. A positive ankle height does not certify sole clearance on a curb.
  const path = new Map()
  const tracks = /(?:Fore|Hind)leg ([0-3]) frame (\d+) ground .*? ankle (V\([^)]+\))/g
  let low = Infinity, peak = 0, reversal = 0, lowest, jump, back
  for (const [,leg,sample,value] of log.matchAll(tracks)) {
    const f = +sample, at = point(value), key = leg+'/'+f
    if (f<1 || f>216) continue
    assert(!path.has(key) && at.every(Number.isFinite), 'Invalid joint at '+key)
    const b = path.get(leg+'/'+(f-1)), a = path.get(leg+'/'+(f-2))
    if (at[2]<low) { low=at[2]; lowest=key }
    path.set(key,at)
    if (!b) continue
    const step = diff(at,b), travel = length(step)
    if (travel>peak) { peak=travel; jump=key }
    if (!a || !travel) continue
    // Distance retraced along the direction of the incoming step.
    const before = diff(b,a), span = length(before)
    if (!span) continue
    const reverse = Math.min(span,-step.reduce((s,x,i)=>s+x*before[i],0)/span)
    if (reverse>reversal) { reversal=reverse; back=leg+'/'+(f-1) }
  }
  assert.equal(path.size,4*216,'Incomplete nine-second street run')
  console.log(file, 'leg/frame, centimetres. Lowest ankle', fixed(low),lowest,
    'largest step',fixed(peak),jump,'reversal',fixed(reversal),back)
  // A cable can displace the soft pad through the street while the
  // ankle is clear. Check the lowest published vertex of every foot.
  if (log.includes('Tread print ') || process.argv.includes('--soles')) {
    const prints = new Set()
    let floor = Infinity, foot
    for (const [,sample,leg,z] of log.matchAll(/Tread print (\d+) leg (\d+) ankle \S+ lowest (\S+)/g)) {
      if (+sample<1 || +sample>216) continue
      const key = leg+'/'+sample
      assert(path.has(key) && !prints.has(key) && Number.isFinite(+z), 'Invalid sole at '+key)
      if (+z<floor) { floor=+z; foot=key }
      prints.add(key)
    }
    assert.equal(prints.size,path.size,'Missing sole samples')
    console.log(file, 'lowest sole',fixed(floor),'cm at',foot)
    assert(floor>=-.25,'Sole below street by '+fixed(-floor)+' cm at '+foot)
  }
  const seats = new Map()
  for (const [,frame,leg,receiver,item] of log.matchAll(/Tread seat (\d+) form 0 leg ([0-3]) wall 0 receiver (\d+) slot (\d+) ankle /g))
    seats.set(frame + '/' + leg, receiver + '/' + item)
  // Include both wrists outside the first diagonal. A receiver can
  // lift a free ankle for just one tick. Report the shorter vertical
  // displacement without confusing a planted, moving tread with a hop.
  let hop=0, highestStep='none'
  for (let leg=0;leg<4;leg++) for (let f=2;f<216;f++) {
    if (seats.has((f-1)+'/'+leg)||seats.has(f+'/'+leg)||seats.has((f+1)+'/'+leg)) continue
    const z=path.get(leg+'/'+f)[2]
    const retrace=z-Math.max(path.get(leg+'/'+(f-1))[2],path.get(leg+'/'+(f+1))[2])
    if (retrace>hop) {hop=retrace;highestStep=leg+'/'+f}
  }
  console.log(file, 'largest free ankle vertical reversal',fixed(hop),'cm at',highestStep)
  const rows = new Map()
  const pattern = /Hindleg ([23]) frame (\d+) .*?ankle (V\([^)]+\)) knee (V\([^)]+\)) hip (V\([^)]+\))/g
  for (const [,leg,frame,heel,joint,socket] of log.matchAll(pattern)) {
    const ankle = point(heel), knee = point(joint), hip = point(socket)
    const a = diff(knee,ankle), b = diff(hip,knee)
    const cosine = a.reduce((sum,v,i) => sum + v*b[i],0) / (length(a)*length(b))
    const angle = 180/Math.PI * Math.acos(Math.max(-1,Math.min(1,cosine)))
    assert(Number.isFinite(angle), 'Invalid joint at ' + frame)
    const key = frame + '/' + leg
    rows.set(key, {ankle,angle,receiver:seats.get(key)})
  }

  const planted = [], reversed = [0,0,0]
  let anchor, stances=0, slide=0
  for (let frame=42;frame<=69;frame++) {
    const bearing = rows.get(frame + '/2')
    assert(bearing, 'Missing hind leg at ' + frame)
    if (bearing.receiver) {
      planted.push(bearing)
      if (!anchor) { anchor=bearing.ankle; stances++ }
      slide=Math.max(slide,length(diff(anchor,bearing.ankle)))
    } else anchor=undefined
    const window = [-1,0,1].map(offset => rows.get((frame+offset) + '/3'))
    if (window.some(leg => !leg || leg.receiver)) continue
    const [a,b,c] = window.map(leg => leg.ankle)
    // Only the shorter portion of a one-frame reversal is retraced.
    for (let i=0;i<3;i++) {
      const first = b[i]-a[i], next = c[i]-b[i]
      if (first*next < 0) reversed[i] = Math.max(reversed[i], Math.min(Math.abs(first),Math.abs(next)))
    }
  }
  assert(planted.length && planted.every(p => p.receiver === planted[0].receiver), 'No comparable single stance')
  const angle = planted.map(p => p.angle)
  const drift = Math.max(...planted.map(p => length(diff(p.ankle,planted[0].ankle))))
  console.log(file, planted.length, 'seated poses, knee', fixed(Math.min(...angle)), 'to', fixed(Math.max(...angle)),
    'deg, heel travel', fixed(drift), 'cm across', stances, 'stances, continuous travel', fixed(slide),
    'cm, free ankle retraced XYZ', reversed.map(fixed).join('/'), 'cm')
}
