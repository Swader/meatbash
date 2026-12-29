// Check the cabinet itself during a filmed shop throw. A centre ray
// misses the canopy cutting across the top of a rotating shelf.
import fs from 'node:fs'
import assert from 'node:assert/strict'

const paths = process.argv.slice(2)
assert(paths.length, 'Pass a Breach recording log')
for (const path of paths) {
  const log = fs.readFileSync(path, 'utf8')
  const rows = new Map()
  for (const match of log.matchAll(/Display view (\d+) at ([\d.]+) held ([01]) centre ([01]) rim ([01]{4}) margins ([-\d.]+) ([-\d.]+) ([-\d.]+) ([-\d.]+)/g)) {
    const [,frame,time,held,centre,rim] = match
    const edges = match.slice(6,10).map(Number)
    assert(edges.every(Number.isFinite),match[0])
    rows.set(+frame,{frame:+frame,time:+time,held:+held,centre:+centre,rim,edges})
  }
  const frames = Array.from(rows.values())
  const start = frames.findIndex((f,i)=>!f.held && frames[i-1]?.held)
  const spent = log.match(/Throw spent (\d+) (receiver \d+ point [-\d.]+ [-\d.]+ [-\d.]+)/)
  assert(start>0 && spent && log.includes('Projectile struck'),path+' missing cabinet release or impact')
  const contact = frames.findIndex((f,i)=>i>=start && f.frame===Number(spent[1])-1)
  assert(contact>=start,path+' missing view at contact')
  const touches = Array.from(log.matchAll(/Display touch (\d+) (receiver \d+ point [-\d.]+ [-\d.]+ [-\d.]+) clear ([01])/g))
    .filter(m=>Number(m[1])===frames[contact].frame && m[2]===spent[2])
  assert(touches.length,path+' missing contact on the displayed frame')
  const clear = touches.every(m=>m[3]==='1')
  const flight = frames.slice(start,contact+1)
  assert(flight.every((f,k)=>f.frame===frames[start-1].frame+k+1 && !f.held),path+' missing flight frame')
  const firstHit = flight.at(-1)
  const blocked = flight.filter(f=>!f.centre || f.rim!=='1111')
  console.log(path,flight.length,'flight samples,',flight.filter(f=>f.centre).length,'centres,',
    flight.length-blocked.length,'with centre and four extrema clear, contact point at',firstHit.time,clear?'unobstructed':'blocked')
  // A clear contact ray can coexist with a crop or a whip pan. Report
  // both through contact, including the first frame after release.
  const lens = new Map(Array.from(log.matchAll(/Lens motion (\d+) time (\S+) pitch (\S+) yaw (\S+) boom (\S+)/g),
    ([,f,t,p,y,b])=>[Number(f),[+p,+y,+b,+t]]))
  if(lens.size){
    // The cabinet can already be in hand when a post forces the eye
    // through the player. A lateral cut can keep the same boom and yaw.
    const lift=frames.slice(0,start).filter(f=>f.held)
    for (const {frame} of lift) {
      const a=lens.get(frame-1),b=lens.get(frame)
      assert(b&&b.every(Number.isFinite),path+' missing lift pose at '+frame)
      if(!a&&frame===lift[0].frame) continue
      assert(a&&a.every(Number.isFinite),path+' broken lift at '+frame)
      if(Math.abs(b[2]-a[2])>121) {
        console.error(path,'abrupt camera retraction or extension during lift at',frame)
        process.exitCode=1
      }
    }
    for (const [,time] of log.matchAll(/Camera transition at ([\d.]+) moved /g)) {
      // The transition stamp rounds to hundredths of a second.
      if (+time<lift[0].time-.006||+time>firstHit.time+.006) continue
      console.error(path,'camera cut between lift and contact at',time)
      process.exitCode=1
    }
    const peak=[0,0,0]
    let extension=0
    for(const {frame} of flight){
      const a=lens.get(frame-1),b=lens.get(frame)
      assert(a&&b&&[...a,...b].every(Number.isFinite),path+' missing lens pose at '+frame)
      extension=Math.max(extension,b[2]-a[2])
      for(let i=0;i<3;i++){
        const d=Math.abs(b[i]-a[i])%360
        peak[i]=Math.max(peak[i],i===2?a[i]-b[i]:Math.min(d,360-d))
      }
    }
    // Apply the street camera's transition limits to the throw.
    // The change in boom catches a cut with no change of aim.
    if (peak[1]>16 || Math.max(extension,peak[2])>121) {
      console.error(path,'abrupt camera transition during flight')
      process.exitCode = 1
    }
    // The broken shelf can disappear while the eye is still returning
    // through the shop. Measure the boom through FReleaseView's 375 ms
    // rebound, independently of flight and any subsequent mouse turn.
    let recoveryStep=0
    for(const [f,b] of lens){
      if(f<=firstHit.frame||b[3]>firstHit.time+.375) continue
      const a=lens.get(f-1)
      assert(a&&[a[2],b[2],b[3]].every(Number.isFinite),path+' missing rebound pose at '+f)
      recoveryStep=Math.max(recoveryStep,Math.abs(b[2]-a[2]))
    }
    if(recoveryStep>121){
      console.error(path,'abrupt camera retraction or extension on rebound',recoveryStep.toFixed(2),'cm')
      process.exitCode=1
    }
    const [pitch,yaw,retract]=peak.map(x=>x.toFixed(2))
    console.log('Peak step through contact, pitch',pitch,'deg, yaw',yaw,'deg, retraction',retract,'cm')
  }
  const recovery = rows.get(firstHit.frame+1)
  if(recovery) console.log('Rebound',recovery.time,'centre',recovery.centre,'rim',recovery.rim)
  for(const f of blocked){
    const missing = Array.from('LRTB').flatMap((side,i)=> f.rim[i]==='0' ? [side+(f.edges[i]<0?' outside':' occluded')] : [])
    console.log(f.time.toFixed(3),f.centre?'':'centre hidden',missing.join(', '))
  }
  if(!clear || blocked.length) process.exitCode = 1
}
