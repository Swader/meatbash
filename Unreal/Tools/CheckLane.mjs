import { readFileSync } from 'node:fs'
import { strict as assert } from 'node:assert'

// A rival entering the shot from behind should not reverse a
// lane camera while the player's input is steady. Compare both the
// requested arm and the resulting camera over the next third second.
const angle = (a,b) => Math.abs((((b-a)%360)+540)%360-180)
const xy = s => ['X','Y'].map(k => Number(s.match(new RegExp(k+'=([-0-9.]+)'))?.[1]??0))
const bearing = ([x,y]) => Math.atan2(y,x)*180/Math.PI
function measure(file){
  const frames=[]
  let current
  for(const row of readFileSync(file,'utf8').split(/\r?\n/)){
    const c=row.match(/Exchange view (\S+) player (V\([^)]*\)) foe (V\([^)]*\)) goal (V\([^)]*\)) .* lane (\S+) facing (\S+)/)
    if(c){
      const [x,y]=xy(c[2]), [a,b]=xy(c[3])
      current={time:+c[1],goal:bearing(xy(c[4])),lane:+c[5],input:+c[6],behind:angle(+c[6],bearing([a-x,b-y]))>=90}
    }
    const lens=row.match(/Lens motion (\d+) time (\S+) pitch (\S+) yaw (\S+) boom (\S+)/)
    if(lens&&current&&+lens[2]===current.time){
      assert([current.time,current.goal,current.lane,current.input,+lens[4]].every(Number.isFinite),'Invalid camera sample')
      frames.push({...current,id:+lens[1],yaw:+lens[4]})
      current=undefined
    }
  }
  assert(frames.length>24,'Missing paired exchange view and lens samples')
  const samples=[]
  for(let i=1;i<frames.length;++i){
    const a=frames[i-1],b=frames[i]
    if(Math.min(a.lane,b.lane)<.8||!a.behind||!b.behind) continue
    assert.equal(b.id,a.id+1,'Missing lens sample during a rear approach')
    if(angle(a.input,b.input)>3)continue
    let yaw=0,input=0
    for(let j=i;j<frames.length;j++){
      const n=frames[j],p=frames[j-1]
      if(n.time-a.time>.33||n.lane<.8||!n.behind)break
      input+=angle(p.input,n.input)
      if(input>12)break
      yaw=Math.max(yaw,angle(a.yaw,n.yaw))
    }
    samples.push({at:b.time,turn:angle(a.goal,b.goal),yaw})
  }
  assert(samples.length,'No opposing approach in a vehicle lane')
  const turn=samples.reduce((a,b)=>a.turn>b.turn?a:b),pan=samples.reduce((a,b)=>a.yaw>b.yaw?a:b)
  console.log(file, 'samples',samples.length,'largest goal turn',turn.turn.toFixed(2),'at',turn.at,'peak pan within 330 ms',pan.yaw.toFixed(2),'starting near',pan.at)
  return turn.turn<=90&&pan.yaw<=45
}
assert(process.argv.length>2,'Pass a Masonry.log or PackageMasonry.log')
let ok=true
for(const file of process.argv.slice(2))if(!measure(file))ok=false
if(!ok)process.exitCode=1
