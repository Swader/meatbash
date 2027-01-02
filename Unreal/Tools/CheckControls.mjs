// The replay injects raw counts and keys through APlayerController.
// Measure input, the final view and the body after the solver runs.
import fs from 'node:fs'
import assert from 'node:assert/strict'
const log=fs.readFileSync(process.argv[2],'utf8')
const crossing=log.includes('-StreetCrossing')
const circuit=log.includes('-StreetCircuit')
const gait=log.includes('-StreetGait')
const giantGait=log.includes('-StreetGiantGait')
const duel=log.includes('-StreetDuel')
const defence=log.includes('-StreetDefence')
const frames=defence?2160:circuit||gait||duel?1440:giantGait?480:crossing?408:288
const rows=[],eyes=[]
for(const line of log.split(/\r?\n/)) {
  const match=/LogTemp: Display: (Controls|Orbit) (\d+) (.+)/.exec(line)
  if(!match) continue
  const shot=+match[2]
  if(shot===0)continue // last warm-up frame
  const values=match[3].trim().split(/\s+/).filter(x=>!isNaN(Number(x))).map(Number)
  assert(values.every(Number.isFinite),'Invalid sample '+shot)
  if(match[1]==='Orbit') {
    assert.equal(values.length,3)
    const [yaw,pitch,arm]=values
    eyes.push({shot,yaw,pitch,arm})
  } else {
    assert.equal(values.length,24)
    const [t,dx,dy,yaw,pitch,face,x,y,jump,held,roll,vx,vy,vz,px,py,pz,feet,load,web,az,el,charge,stun]=values
    rows.push({shot,t,dx,dy,yaw,pitch,face,x,y,jump,held,roll,vx,vy,vz,px,py,pz,feet,load,web,az,el,charge,stun})
  }
}
const screen=Array.from(log.matchAll(/Player screen (\d+) (\S+) (\S+) (\S+) radius (\S+)/g),m=>m.slice(1).map(Number)).filter(r=>r[0]>0)
assert.equal(screen.length,frames)
for(const [i,[shot,depth,y,z,radius]] of screen.entries()) {
  assert.equal(shot,i+1)
  assert(depth>radius&&Math.abs(y)<.796*depth&&Math.abs(z)<.448*depth,'Lost the player at '+shot)
}
// The root can remain centred with the feet well below the screen.
// Use the actual deformed surface at the rendered gate, including both
// the last gameplay tick and any repeated end-of-capture sample.
const bounds=Array.from(log.matchAll(/Orbit mesh (\S+) left (\S+) right (\S+) top (\S+) bottom (\S+) fov (\S+)/g),
  m=>m.slice(1).map(Number)).filter(r=>r[0]>0)
// Hit stop shortens simulation ticks. Match the exact times of the
// input samples, including both ticks on either side of an impact.
const shotsByTime=new Map(rows.map(({t,shot})=>[t,shot]))
assert.equal(shotsByTime.size,frames,'Missing distinct control times')
assert.deepEqual([...new Set(bounds.map(([t])=>t))],[...shotsByTime.keys()],'Missing projected surface samples')
let clearance=1
for(const [time,left,right,top,bottom,fov] of bounds) {
  assert(left<right&&top<bottom&&left>=0&&right<=1&&top>=0&&bottom<=1,'Player cropped at '+time)
  assert(fov>=77&&fov<=92,'Unbounded field of view at '+time)
  if(shotsByTime.get(time)>frames-24*.8)clearance=Math.min(clearance,left,1-right,top,1-bottom)
}
assert(clearance>.035,'Landing too close to the edge of frame')
console.log('Lock turn margin '+(100*clearance).toFixed(1)+'%')
assert.equal(rows.length,frames)
assert.equal(eyes.length,rows.length)
const hang=log.includes('-StreetHang')||log.includes('-StreetFlank')
const descend=log.includes('-StreetTraverse')
const pendulum=log.includes('-StreetPendulum')
const leapAway=log.includes('-StreetLeap')
const kick=log.includes('-StreetKick')||crossing
const form=log.includes('-StreetMawClimb')?1:log.includes('-StreetStriderClimb')?2:0
if(form)assert(log.includes('Climbing form '+form),'Failed to change form')
const latch=!!form||log.includes('-StreetLatch')
const cable=log.includes('-StreetCable')
const landing=new Map(Array.from(log.matchAll(/Landing pitch (\d+) (\S+)/g),m=>[+m[1],+m[2]]))
const delta=(a,b)=>Math.abs((a-b+540)%360-180)
for(const [i,p] of rows.entries()){
  const lens=eyes[i]
  assert.equal(p.shot,i+1)
  assert.equal(lens.shot,p.shot)
  if(duel||defence) {
    // Target lock steers the lens independently of the raw mouse.
    assert(Number.isFinite(lens.yaw)&&Math.abs(lens.pitch)<90,'Invalid locked camera at '+p.shot)
    continue
  }
  if(i&&(latch||leapAway||hang||kick||descend||pendulum)) {
    const [,x,y,z,r]=screen[i], [,a,b,c]=screen[i-1]
    assert(Math.abs(y/x-b/a)*.63<.16,'Lateral player jump at '+p.shot)
    assert(Math.hypot(x-a,y-b,z-c)<r*1.65,'Camera jumped relative to the body at '+p.shot)
  }
  if((circuit||gait||giantGait||latch||cable||leapAway||hang||kick||descend||pendulum)&&p.pitch>15.25) {
    assert(delta(lens.yaw,p.yaw)<.02&&lens.pitch>=15.24&&lens.pitch<=p.pitch+.02&&p.pitch-lens.pitch<24,
      'Aim left frame while sliding over a ledge at '+p.shot)
  } else assert(delta(lens.yaw,p.yaw)<.02&&Math.abs(lens.pitch-p.pitch)<.02,'Lost camera control at '+p.shot)
  if(i&&(crossing||i<266)) {
    const prev=rows[i-1]
    assert(delta(p.yaw,prev.yaw+p.dx*.15)<.02,'Horizontal sensitivity at '+p.shot)
    if(landing.has(p.shot)) {
      assert((circuit||latch||crossing)&&p.dy===0&&p.pitch>=-15&&p.pitch<=prev.pitch&&prev.pitch-p.pitch<=3.81&&
        Math.abs(p.pitch-landing.get(p.shot))<.01&&p.pz>1200,'Uncommanded camera movement at '+p.shot)
    } else assert(Math.abs(p.pitch-prev.pitch-p.dy*.13)<.02,'Vertical sensitivity at '+p.shot)
  }
}
// A torn cast may leave an independent paw under load. It cannot
// contribute another impulse from a receiver behind the obstruction.
for (const [,f,held] of log.matchAll(/Cast stopped (\d+) tip [01] retaining ([01]) object /g)) {
  const tendon=log.match(new RegExp('Tendon '+f+' stuck (\\d+) span \\S+ rest \\S+ force (\\S+)'))
  if(held==='1')assert(tendon,'Dropped an active climbing stroke with the line at '+f)
  if(tendon)assert(+tendon[1]===0&&+tendon[2]===0,'Snagged line still pulls at '+f)
}
// Test both the force path and the rendered centreline. A guide
// around a solid obstacle legitimately has a longer path.
if(descend||pendulum||latch||kick||leapAway||hang||cable) {
  const skin=Array.from(log.matchAll(/Tendon skin (\d+) run (\S+) chord (\S+) load (\S+) guides (\d+)/g),a=>a.slice(1).map(Number))
  const taut=skin.filter(([,run,chord,force,guides])=>force>98000&&!guides)
  assert(taut.length>(pendulum?7:0)&&taut.every(([,run,chord])=>run<=chord*1.004),'Visible slack while pulling over one body weight')
  const muscle=Array.from(log.matchAll(/Tendon muscle (\d+) run (\S+) chord (\S+) load (\S+) guides (\d+)/g),a=>a.slice(1).map(Number))
  const visible=muscle.filter(([,run,chord,force,guides])=>force>98000&&!guides)
  assert(visible.length===taut.length&&visible.every(([f,run,chord],i)=>f===taut[i][0]&&run<=chord*1.004),'Loose muscle on a loaded span')
  console.log('Visible muscle length beyond chord',Math.max(...visible.map(a=>a[1]-a[2])).toFixed(2),'cm',
    'max taut excess',Math.max(...taut.map(([,run,chord])=>run-chord)).toFixed(2),'cm')
}
// Track an actual material point on the final skin. The centre of
// the ankle can sit in the space between two digits on a narrow rung.
const treads=new Map(Array.from(log.matchAll(/Wall tread (\d+) id (\d+) skin (\S+) vertex (\d+) at V\(X=([^,]+), Y=([^,]+), Z=([^)]+)\) on (\S+) slot (-?\d+)/g),
    m=>[m[1]+' '+m[2],{gap:+m[3],vertex:+m[4],point:m.slice(5,8).map(Number),support:m[8]+' '+m[9]}]))
// An ankle that touches at the start of the substep but pulls
// away when we solve the pose must not still show as pushing.
if(kick||leapAway) {
  const bearing=new Set(Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),m=>m[1]+' '+m[2]))
  const soles=new Map(Array.from(log.matchAll(/Wall pad (\d+) id (\d+) planted .*? miss (\S+)/g),m=>[m[1]+' '+m[2],+m[3]]))
  const impulses=Array.from(log.matchAll(/Push pad (\d+) id (\d+) delta (\S+) contact/g),m=>m[1]+' '+m[2])
  assert(impulses.length,'No push impulses')
  for(const id of impulses){
    assert(bearing.has(id),'Takeoff without bearing at frame and paw '+id)
    assert(treads.get(id)?.gap<=2,'Takeoff skin left the hold at '+id)
    assert(soles.get(id)<=1,'Takeoff lost contact at frame and paw '+id+' by '+soles.get(id)+' cm')
  }
}
if(descend){
  const anchors=Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),a=>a.slice(1).map(Number))
  const skin=new Map(Array.from(log.matchAll(/Skin plant (\d+) id (\d+) gap (\S+)/g),m=>[m[1]+' '+m[2],+m[3]]))
  const first=rows[104],across=rows[144],lower=rows[176]
  console.log('On wall',first.pz,'traverse',first.px-across.px,'drop',across.pz-lower.pz)
  assert(first.pz>680&&first.px-across.px>161&&Math.abs(first.pz-across.pz)<64,'Lost height or failed to traverse')
  assert(across.pz-lower.pz>129&&lower.pz>340,'Failed to reverse down the wall')
  assert(rows.slice(174,190).every(r=>!r.feet&&Math.abs(r.vz)<64),'Did not brake on the wall')
  const bearing=anchors.filter(([f])=>f>=105&&f<=190)
  assert(new Set(bearing.map(b=>b[0])).size>=72,'Insufficient contact during the traverse')
  assert(bearing.every(([f,k,d])=>d<=2&&skin.get(f+' '+k)<=3.1),'Loaded a free foot')
  assert(rows.at(-1).feet>0&&rows.at(-1).pz<155,'Failed to release and land')
  console.log('STREET TRAVERSE PASS')
  process.exit(0)
}
if(pendulum) {
  const arc=Array.from(log.matchAll(/Pendulum (\d+) lock (\S+) length (\S+) tension (\S+) radial (\S+) speed (\S+)/g),m=>m.slice(1).map(Number))
  console.log('Pendulum samples',arc.length,'first',arc[0],'last',arc.at(-1))
  assert(arc.length>23&&arc.every(p=>p[1]===arc[0][1]),'Brake failed to hold the rest length')
  assert(arc.every(([,rest,length,tension])=>tension>=0&&(length>=rest-.01||tension===0)),'Slack line applied force')
  assert(arc.filter(([,rest,length,tension,radial,speed])=>tension>10000&&speed>255).length>=8,'No weighted arc')
  assert(arc.some(p=>p[4]<-100)&&arc.some(p=>p[4]>100),'No reversal under load')
  assert(rows.at(-1).feet>0,'Missing final landing')
  const breaks=Array.from(log.matchAll(/Broken fork (\d+) site (-?\d+) limb (\d+) moment (\S+) kNm mass (\S+) kg remaining (\d+)/g),a=>a.slice(1).map(Number))
  const hits=Array.from(log.matchAll(/Branch impulse (\d+) arrest (\S+) returned (\S+) Ns/g),a=>a.slice(1).map(Number))
  assert(/Bracket failure .* kN at/.test(log),'The wall fixture stayed rigid')
  assert(breaks.length&&breaks.every(([f,site,k,moment,kg,mask])=>moment>=3.2&&kg>0&&!(mask&(1<<k))),
    'Fork survived its failure load or produced no moving wood')
  assert(new Set(breaks.map(([,site,k])=>site+' '+k)).size===breaks.length,'The same branch broke twice')
  assert(hits.length&&hits.every(([f,arrest,returned])=>arrest>0&&returned>0&&breaks.some(b=>b[0]===f)),
    'Branch either swallowed the full blow or passed through the body')
  assert(rows.slice(-12).every(p=>p.pz<160)&&rows.at(-1).feet>1,'The body hung in the tree after the release')
  console.log('STREET PENDULUM PASS',breaks.length,'branches')
  process.exit(0)
}
if(hang) {
  const anchors=Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),a=>a.slice(1).map(Number))
  const held=rows.slice(113,158)
  const heights=held.map(p=>p.pz)
  const travel=Math.max(...held.map(p=>Math.hypot(p.px-held[0].px,p.py-held[0].py,p.pz-held[0].pz)))
  console.log('Stationary interval',Math.min(...heights),Math.max(...heights),'total drift',travel)
  assert(travel<24,'Drifting around the corner in a stationary hang')
  assert(held.every(p=>!p.feet&&!p.jump&&!p.roll&&!p.load&&p.pz>680),'Lost wall adhesion')
  assert(Math.max(...heights)-Math.min(...heights)<24,'Climbing without a command or sliding')
  assert(held.every(p=>anchors.some(([f,id,d])=>f===p.shot&&d<=2)),'Wall hang without support')
  const taut=Array.from(log.matchAll(/Tendon (\d+) stuck (\d+) span/g),a=>a.slice(1).map(Number))
  assert(held.every(p=>taut.some(([f,on])=>p.shot===f&&!on)),'Tendon did not hand off to paws')
  const peel=Array.from(log.matchAll(/Wall force (\d+) id (\d+) weight (\S+)/g),a=>a.slice(1).map(Number))
    .filter(([f])=>f>=160)
  assert(peel.length>=2&&peel.every(([f,id])=>f<166&&id<2&&id===peel[0][1])&&peel[0][2]>peel.at(-1)[2],
    'Missing progressive peel from one fixed forepaw')
  assert(rows.slice(161,180).some(p=>p.vz<-390&&p.pz<held[0].pz-115),'Suspended after release')
  assert(rows.at(-1).feet>0,'Missing drop landing')
  // This includes the first pose after wall influence reaches zero.
  // Yaw alone is ambiguous when the back is nearly vertical.
  const turns=Array.from(log.matchAll(/Body turn (\d+) degrees (\S+)/g),a=>a.slice(1).map(Number))
    .filter(([f])=>f>=160&&f<=172)
  assert(turns.length===13&&turns.every(([f,d],i)=>f===160+i&&d>=0&&d<45),
    'Missing turn samples or abrupt body reversal while releasing the last hand')
  console.log('Largest drop turn',Math.max(...turns.map(([,d])=>d)),'degrees')
  console.log('STREET WALL HANG PASS')
  process.exit(0)
}
if(crossing) {
  const turns=Array.from(log.matchAll(/Wall jump (\d+) feet (\d+) launch (\S+) (\S+) (\S+)/g),a=>a.slice(1).map(Number))
  const span=Array.from(log.matchAll(/Tendon (\d+) stuck (\d+) span (\S+) rest (\S+) force (\S+)/g),m=>m.slice(1).map(Number))
  const hook=span.find(([f,stuck,,rest,force])=>f>128&&stuck&&force>1000)
  assert(turns.length===1&&turns[0][1]>=2&&turns[0][4]>250,'No loaded takeoff')
  const launch=turns[0][0]
  assert(hook&&hook[0]>launch+12&&hook[2]>500,'No second cast across the street')
  const grip=Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),m=>m.slice(1).map(Number))
  const skin=new Map(Array.from(log.matchAll(/Skin plant (\d+) id (\d+) gap (\S+)/g),m=>[m[1]+' '+m[2],+m[3]]))
  assert(grip.every(([f,k,d])=>d<=2&&skin.get(f+' '+k)<=3.1),'Loaded a free foot on the crossing')
  assert(rows.slice(launch,hook[0]-1).every(p=>!p.feet&&!p.web)&&
    !grip.some(([f])=>f>launch&&f<hook[0]),'Mid-air support before the next cast')
  const coast=rows.slice(launch,hook[0]-1)
  assert(coast.every((p,i)=>!i||Math.abs((p.vz-coast[i-1].vz)*24+980)<22),
    'Unexpected acceleration during transfer')
  assert(coast.some(p=>p.vz>200)&&rows[hook[0]-1].vz<-200,'No ballistic reversal before second hook')
  const far=grip.filter(([f])=>f>=hook[0]&&rows[f-1].py<-570)
  console.log('Second hook',hook,'far grips',far.length,'exit',rows.at(-1).py,rows.at(-1).pz)
  assert(new Set(far.map(p=>p[0])).size>15,'No climbing purchase across the road')
  assert(rows.slice(-8).every(p=>p.py<-870&&p.pz>2350&&p.feet>1),'Missed far roof')
  assert(landing.size&&rows.at(-1).pitch<=-14,'No view of the roof after crossing')
  console.log('STREET CROSSING PASS')
  process.exit(0)
}
if(kick) {
  const jump=Array.from(log.matchAll(/Wall jump (\d+) feet (\d+) launch (\S+) (\S+) (\S+)/g),a=>a.slice(1).map(Number))
  assert.equal(jump.length,1,'Missing wall impulse or repeat in open air')
  const [shot,feet,vx,vy,vz]=jump[0]
  assert(rows[145].jump&&shot>=149&&shot<=150&&feet>=1&&vy<-200&&vz>250,'Weak kick from rest')
  const hold=rows.slice(120,145)
  const loads=Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),a=>a.slice(1).map(Number))
  assert(hold.every(p=>!p.feet&&Math.abs(p.vz)<45&&loads.some(([f,id,d])=>f===p.shot&&d<=2)),
    'Missing stationary wall support before kick')
  assert(!Array.from(log.matchAll(/Tendon (\d+) stuck 1/g)).some(m=>+m[1]>120),'Rope assisted wall launch')
  const links=Array.from(log.matchAll(/Wall link (\d+) id (\d+) hip .*? extension (\S+) angle/g),a=>a.slice(1).map(Number))
  const pads=Array.from(log.matchAll(/Wall pad (\d+) id (\d+) planted \S+ grip \S+ x (\S+) y (\S+) z (\S+) miss (\S+)/g),a=>a.slice(1).map(Number))
  let best=0
  for(const id of [2,3]){
    const planted=pads.filter(([f,k])=>k===id&&f>=145&&f<shot)
    if(planted.length!==shot-145||!planted.every(p=>p[5]<1&&Math.hypot(...[2,3,4].map(i=>p[i]-planted[0][i]))<1))continue
    const leg=links.filter(([f,k])=>k===id&&f>=145&&f<=shot)
    if(!loads.some(([f,k])=>f===shot&&k===id)||leg.length!==shot-144)continue
    const extension=leg.at(-1)[2]-Math.min(...leg.slice(0,-1).map(p=>p[2]))
    best=Math.max(best,extension)
  }
  const driven=Array.from(log.matchAll(/Push pad (\d+) id (\d+) delta (\S+) contact/g),a=>a.slice(1).map(Number))
    .filter(([f,id])=>f===shot&&id>=2)
  assert(driven.length&&driven.every(([f,id])=>pads.some(([t,k,x,y,z,d])=>t===f&&id===k&&d<=1)),
    'A loaded heel left the wall before its final extension')
  console.log('Planted hind leg extension',best)
  assert(best>.15,'Rear leg did not compress and extend through a fixed push')
  // Gravity governs the ballistic arc up to the first actual collision.
  // This route can hit the cable before it reaches the traffic light.
  const impact=Array.from(log.matchAll(/Contact at (\d+) with/g),m=>+m[1]).find(f=>f>shot)
  assert(impact>shot+19&&impact<shot+60,'No collision at the end of the jump')
  const flight=rows.slice(shot,impact-1)
  assert(flight.every(p=>!p.feet&&!p.web)&&Math.max(...flight.map(p=>p.pz))-hold.at(-1).pz>80,'No unassisted flight')
  assert(flight.slice(1).every((p,i)=>Math.abs((p.vz-flight[i].vz)*24+980)<22),
    'Unexpected acceleration before the first collision')
  assert(rows.slice(shot,shot+30).every(p=>!p.web&&!p.load),'Extra thrust after takeoff')
  const signals=Array.from(log.matchAll(/Signal strike (\d+) returned (\S+) work (\S+) J/g),m=>m.slice(1).map(Number))
  const flex=Array.from(log.matchAll(/Signal flex (\d+) tip (\S+) cm/g),m=>m.slice(1).map(Number))
  assert(signals.some(([f,j,w])=>f>=impact&&j>0&&w>0),'No load on the signal arm')
  const crest=Math.max(...flex.map(f=>f[1]))
  assert(crest>10&&crest<160&&flex.at(-1)[1]<crest*.12,'Signal failed to flex and settle')
  console.log('Signal displacement',crest,'cm')
  assert(rows.at(-1).feet>0,'Missing final landing')
  console.log('STREET WALL KICK PASS',jump[0])
  process.exit(0)
}
if(leapAway) {
  const leaps=Array.from(log.matchAll(/Wall jump (\d+) feet (\d+) launch (\S+) (\S+) (\S+)/g),a=>a.slice(1).map(Number))
  assert.equal(leaps.length,1,'Missing wall impulse or repeat in open air')
  const [shot,feet,vx,vy,vz]=leaps[0]
  assert(rows[81].jump&&shot>=85&&shot<=86&&feet>=1&&vy<-200&&vz>250,'Weak or misdirected wall launch')
  assert(rows.slice(82,shot-1).every(p=>p.load>0&&!p.web),'No compression before launch')
  const pushes=Array.from(log.matchAll(/Push pad (\d+) id (\d+) delta (\S+) contact/g),a=>a.slice(1).map(Number))
  const supports=new Set(Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift/g),a=>a[1]+' '+a[2]))
  assert(pushes.every(([f,i])=>supports.has(f+' '+i)),'Pushed without contact')
  const heels=pushes.filter(p=>p[1]>=2&&p[2]>10)
  assert([2,3].some(id=>new Set(heels.filter(p=>p[1]===id).map(p=>p[0])).size>=2),'No sustained rear push')
  const points=new Map()
  for (const [,f,id,xyz] of log.matchAll(/Push pad (\d+) id (\d+) delta [\d.]+ contact V\(([^)]+)\)/g)) {
    if(points.has(id))assert.equal(points.get(id),xyz,'Changed push surface during extension')
    points.set(id,xyz)
  }
  assert(points.size>0,'Missing push positions')
  const start=rows[shot-1],flight=rows.slice(shot,shot+33)
  assert(start.pz>720&&flight.every(p=>!p.feet&&!p.load),'Lost the aerial interval')
  assert(Math.max(...flight.map(p=>p.pz))-start.pz>120&&start.py-flight.at(-1).py>225,'Wall hop failed to separate')
  assert(flight.some(p=>p.shot===98&&p.jump)&&flight.some(p=>p.web>.8),'No airborne retry or glide')
  assert(!Array.from(log.matchAll(/Tendon (\d+) stuck 1/g)).some(m=>+m[1]>shot),'Reattached during escape')
  assert(rows.at(-1).feet>0,'No landing')
  console.log('STREET WALL JUMP PASS',leaps[0])
  process.exit(0)
}
if(cable) {
  assert(rows.filter(p=>p.shot>=28).every(p=>p.pitch===37.30&&p.yaw===90),'Wire cast changed the input direction')
  const loads=Array.from(log.matchAll(/Wire load (\d+) slot (\d+) kN (\S+) bend (\S+)/g),a=>a.slice(1).map(Number))
  assert(loads.length>=4&&loads[0][2]<.1&&loads.at(-1)[2]>2.4,'No loaded wire failure')
  assert(Math.max(...loads.map(p=>p[3]))>5,'Wire remained rigid')
  assert(loads.slice(0,-1).every(p=>p[2]<=2.4&&p[1]===loads.at(-1)[1]),'Reacquired a broken support')
  assert(rows.at(-1).feet>0&&rows.at(-1).pz<135,'Failed to settle after losing a hold')
  console.log('STREET CABLE PASS',loads.at(-1))
  process.exit(0)
}
if(log.includes('-StreetGiantStrikes')) {
  const hits=[...log.matchAll(/Hand on wall (\S+) (blunt|pierce) radius (\S+) cm effort (\S+)/g)]
  console.log('Colossus wall hits',hits.map(m=>m.slice(1)))
  assert.deepEqual(hits.map(m=>m[2]),['pierce','blunt'],'Missing the two facade contacts')
  assert(+hits[1][3]>2*Number(hits[0][3]),'Fist and point have the same contact patch')
  assert(/Local wall failure, [1-9]/.test(log),'No facade damage')
  process.exit(0)
}
if(duel||defence) {
  const count=pattern=>[...log.matchAll(pattern)].length
  assert(count(/Lock sight [1-9]/g)>frames*.9,'Lost target lock')
  const punches=count(/Stroke \S+ blunt .* by player /g)
  if(duel) {
    const points=count(/Stroke \S+ pierce .* by player /g)
    const cuts=count(/Barb withdrew [^\n]*lost [1-9]/g)
    console.log('Duel contacts',{punches,points,cuts})
    assert(punches>=3&&points>=3&&cuts>=3,'Missing punches or punctures')
    assert(/Local wall failure, [1-9]/.test(log),'No facade breach')
  } else {
    assert(log.includes('Wrist caught at')&&log.includes('Wrist released at'),'No catch and throw')
    assert(log.includes('Palm deflection'),'No parry')
    const late=[...log.matchAll(/Dodge (\S+) arrival \S+ late 1/g)].map(m=>+m[1])
    const reply=[...log.matchAll(/Stroke (\S+) blunt .* by player /g)].map(m=>+m[1])
    assert(late.some(t=>reply.some(r=>r>t&&r-t<1.3)),'No late dodge into a counter')
    assert(rows.some(p=>p.shot>=84*24&&p.stun>0)&&/Stroke \S+ blunt .* by rival /.test(log),'No unguarded hit')
  }
  console.log(duel?'DUEL EVENTS PASS':'DEFENCE EVENTS PASS')
  process.exit(0)
}
if(gait||giantGait) {
  const size=giantGait?'32 t':'100 kg'
  const speed=p=>Math.hypot(p.vx,p.vy)
  const walking=rows.filter(p=>Math.abs(Math.hypot(p.x,p.y)-.32)<.015&&speed(p)>45&&p.feet)
  assert(walking.length>=12,'Walk never settled onto the feet')
  assert(rows.some(p=>p.shot>=90&&p.shot<=118&&speed(p)<35&&p.feet>=2),'No planted stop')
  assert(rows.some(p=>p.shot>108&&p.shot<177&&p.vx< -100&&delta(p.face,0)<55),'No backpedal')
  assert(rows.some(p=>p.vx>480)&&rows.some(p=>p.vy>220),'Missing sprint or turn')
  assert(rows.some(p=>p.py>640),'Did not reach the footpath')
  assert(/Local wall failure, [1-9][0-9]* kg released/.test(log),'No market rubble')
  assert(rows.some(p=>p.shot>(giantGait?230:1008)&&p.px>1200&&p.py>505&&p.feet>0&&speed(p)>55),'No strides at the broken wall')
  console.log('STREET GAIT PASS',size,walking.length,'walking samples')
  process.exit(0)
}
if(circuit) {
  const high=rows.filter(p=>p.pz>1400&&p.feet>0)
  assert(high.length>24&&Math.max(...high.map(p=>p.px))-Math.min(...high.map(p=>p.px))>700,'No roof crossing')
  assert(rows.some(p=>p.shot>300&&p.pz<125),'Missing drop to the street')
  const broken=log.match(/Local wall failure, [1-9][0-9]* kg released/)
  assert(broken,'No market rubble')
  const after=rows.filter(p=>p.shot>1008)
  assert(after.some(p=>Math.hypot(p.px-1710,p.py-820)<220),'Missed the damaged pier')
  const signal=Math.min(...after.map(p=>Math.hypot(p.px-739,p.py-712)))
  assert(signal<125,'Missed the traffic signal by '+signal+' cm')
  console.log('STREET CIRCUIT PASS',high.length,'roof frames, mast distance',signal)
  process.exit(0)
}
if(latch) {
  const rope=Array.from(log.matchAll(/Tendon (\d+) stuck (\d+) span (\S+) rest (\S+) force (\S+) swing (\S+) wall (\d+) grip (\S+) feet (\d+) height (\S+)/g),a=>a.slice(1).map(Number))
  assert(landing.size>3&&landing.size<=32&&Math.abs(rows.at(-1).pitch+15)<.02&&
    landing.keys().next().value>rope.filter(r=>r[6]).at(-1)[0],'No view over the landing')
  const moving=rope.filter(([f,stuck,len,rest,force,swing])=>stuck&&force>1000&&swing>180)
  const wall=rope.filter(([f,stuck,len,rest,force,swing,on,grip,hands])=>on&&grip>.5&&hands>0)
  // Count actual contact at the animated sole. A trace alone can hit
  // a surface even when the limb cannot reach it. Verify every paw
  // holds still across multiple frames as the trunk continues to move.
  const pads=Array.from(log.matchAll(/Wall pad (\d+) id (\d+) planted (\S+) grip (\S+) x (\S+) y (\S+) z (\S+) miss (\S+)/g),a=>a.slice(1).map(Number))
  // A toe that only touched the masonry before a quick replant
  // is not a sustained support. Check positive vertical force too.
  const push=new Map(Array.from(log.matchAll(/Wall force (\d+) id (\d+) weight (\S+)/g),a=>[a[1]+' '+a[2],+a[3]]))
  if(form===2) {
    // Count only concurrent forces. A foot can reuse a hold after
    // another releases it, but the two pads must not share a point.
    const hands=new Map(Array.from(log.matchAll(/Roof transfer (\d+) leg (\d+) from V\(X=([^,]+), Y=([^,]+), Z=([^)]+)\)/g),
      m=>[+m[2],m.slice(1).map(Number)]))
    const planted=Array.from(log.matchAll(/Roof pressure (\d+) leg (\d+) foot V\(X=([^,]+), Y=([^,]+), Z=([^)]+)\)/g),
      m=>m.slice(1).map(Number))
    const transfer=[]
    for(const id of [0,5]){
      const wrist=hands.get(id)
      assert(wrist,'Missing foreleg on the parapet '+id)
      const [f,,x,y,z]=wrist
      let length=0
      for(const [at,leg,a,b,c] of planted){
        if(leg!==id||at!==f+length||Math.hypot(x-a,y-b,z-c)>1) continue
        length++
      }
      transfer.push(length)
    }
    assert(hands.get(0)[0]===hands.get(5)[0]&&Math.min(...transfer)>=2,
      'The parapet released before both front legs could brace')
    console.log('Fixed contact through roof transfer',transfer,'frames')
    const spacing=new Map(), radii=new Map()
    for(const [,f,r] of log.matchAll(/Player screen (\d+) .*? radius (\S+)/g))radii.set(+f,+r)
    let pairs=0, minimum=Infinity
    for(const [,f,id,weight,x,y,z] of log.matchAll(/Wall force (\d+) id (\d+) weight (\S+) point V\(X=([^,]+), Y=([^,]+), Z=([^)]+)\)/g)) {
      if(+weight<=.05)continue
      const previous=spacing.get(+f)??[]
      for(const [leg,a,b,c] of previous){
        assert(leg!==id,'Duplicate contact on a single paw at '+f)
        const distance=Math.hypot(x-a,y-b,z-c)
        minimum=Math.min(minimum,distance)
        pairs++
        assert(distance>=2*.184*radii.get(+f)-.05,'Overlapping loaded wrists at '+f+' on '+leg+' and '+id)
      }
      previous.push([id,+x,+y,+z])
      spacing.set(+f,previous)
    }
    assert(pairs>0,'Missing simultaneous wall forces')
    console.log('Loaded wrist pairs',pairs,'closest centres',minimum.toFixed(2),'cm')
  }
  let contacts=0
  const footCount=form?6:4
  // Check the climb between the signal arm and the last balcony.
  // A paw first planted on top of the roof cannot satisfy this.
  const vertical=rope.filter(r=>r[7]>=.9&&r[9]>660&&r[9]<1200)
  const sides=[0,0]
  for(const [frame] of vertical) for(let leg=0;leg<footCount;leg++) {
    const load=push.get(frame+' '+leg)
    if(load>.05)sides[leg%2]+=load
  }
  console.log('Vertical impulse by side in body weight seconds',sides.map(x=>+(x/24).toFixed(2)))
  assert(vertical.length>=12&&Math.min(...sides)>.15*(sides[0]+sides[1]),'One-sided climb before the parapet')
  if(!form) {
    // At the last ladder transfer, neither a hand nor a rope can
    // substitute for a hind foot pressing off a real rung. Check the
    // same sole at the start of the force step and in the final pose.
    // Follow the throw that bridges the last rungs to the parapet.
    // Time below the surface of the shoulder is invisible to the player.
    const tip=Array.from(log.matchAll(/Reaching tissue (\d+) tip (\S+) outside (\S+) face (\S+)/g),a=>a.slice(1).map(Number))
    const showing=tip.filter(([f,,outside,face])=>outside>8&&face>180&&rows[f-1]?.pz>935)
    const wrist=showing.filter(([f],i)=>i&&f===showing[i-1][0]+1)
    assert(wrist.length>=2,'The climbing cast shot straight out of the shoulder')
    let drive=0
    for(const [f,span] of showing){
      const step=rope.find(a=>a[0]===f)
      assert(step&&!step[1]&&!step[4],'Tendon pulling before the tip lands')
      const last=tip.find(t=>t[0]===f-1)
      if(last)assert(span-last[1]<=50,'The tip skipped half a metre during a transfer')
      if(pads.some(([at,id,plant,,,,,miss])=>at===f&&id>=2&&plant>.45&&miss<=1&&push.get(f+' '+id)>.05))drive++
    }
    assert(drive>=2,'A hind foot must drive the shoulder as the tether emerges')
    console.log('Visible cast',showing.length,'frames, heel drive',drive)
    const transfer=new Set(vertical.filter(r=>r[9]>=935&&r[9]<=1180).map(r=>r[0]))
    const reach=new Map(Array.from(log.matchAll(/Wall link (\d+) id (\d+) hip .*? extension (\S+) angle/g),
      m=>[m[1]+' '+m[2],+m[3]]))
    const heels=new Set(),last=[null,null,null,null]
    const arms=[0,0],flexed=[0,0]
    let stroke=0
    for(const p of pads) {
      const [f,id,plant,,x,y,z,miss]=p
      if(!transfer.has(f)||plant<.45||miss>1||!(push.get(f+' '+id)>.05))continue
      const tread=treads.get(f+' '+id)
      assert(tread?.gap<=2,'No skin at the loaded hold on '+f+' '+id)
      const length=reach.get(f+' '+id)
      if(id<2){
        arms[id]++
        if(length<.93)flexed[id]++
        continue
      }
      heels.add(f)
      const prev=last[id]
      const fixed=prev&&prev.frame+1===f&&Math.hypot(x-prev.x,y-prev.y,z-prev.z)<1&&
        prev.tread.vertex===tread.vertex&&prev.tread.support===tread.support&&
        Math.hypot(...tread.point.map((v,k)=>v-prev.tread.point[k]))<1
      const start=fixed?Math.min(length,prev.start):length
      stroke=Math.max(stroke,length-start)
      last[id]={frame:f,x,y,z,start,tread}
    }
    console.log('Ladder transfer',heels.size,'of',transfer.size,'frames, fixed heel extension',stroke.toFixed(3))
    assert(transfer.size>=10&&heels.size>transfer.size/2,'Suspended by the hands over the ladder')
    assert(stroke>.16,'Hips rose without driving through the fixed heel')
    const near=arms[0]>=arms[1]?0:1
    assert(flexed[near]>=3&&flexed[near]>arms[near]/2,'Elbow locked straight during the transfer')
  }
  for(let leg=0;leg<footCount;leg++) {
    let previous,streak=0,longest=0,loaded=0,held=0
    for(const p of pads) {
      if(p[1]!==leg||p[2]<.99||p[3]<.99||p[7]>1)continue
      const fixed=previous&&p[0]===previous[0]+1&&Math.hypot(...[4,5,6].map(k=>p[k]-previous[k]))<1
      streak=fixed?streak+1:1
      longest=Math.max(longest,streak)
      loaded=push.get(p[0]+' '+leg)>.05?(fixed?loaded+1:1):0
      held=Math.max(held,loaded)
      contacts+=fixed?1:0
      previous=p
    }
    assert(longest>=4,'No sustained purchase for paw '+leg)
    assert(held>=2,'No sustained positive load on paw '+leg)
  }
  assert(contacts>=50&&rope.every(r=>r[8]<=footCount),'Poor wall purchase or duplicate contacts')
  const bearings=Array.from(log.matchAll(/Bearing pad (\d+) id (\d+) drift (\S+)/g),a=>a.slice(1).map(Number))
  const skin=new Map(Array.from(log.matchAll(/Skin plant (\d+) id (\d+) gap (\S+)/g),m=>[m[1]+' '+m[2],+m[3]]))
  assert(bearings.every(([f,k])=>skin.get(f+' '+k)<=3.1),'Loaded a joint without contact at the final skin')
  const drift=Math.max(...bearings.map(r=>r[2]))
  assert(bearings.length>=50&&new Set(bearings.map(r=>r[1])).size===footCount&&drift<=2,
    'Force applied without a seated paw')
  assert(rope.some(r=>r[1]===0&&r[2]===0&&r[6]&&r[9]>1250),'Tendon remained behind the climber')
  console.log('Fixed contact intervals',contacts,'loaded paws',bearings.length,'worst drift',drift,'cm')
  assert(rope.filter(r=>!r[1]).length>3,'No launch travel')
  assert(rope.every(([f,stuck,len,rest,force])=>(stuck&&len>=rest-.1)||force===0),'Pull while flying or slack')
  assert(moving.length>=4,'No loaded swing')
  assert(wall.length>25&&wall.at(-1)[9]-wall[0][9]>650,'No sustained hand-over-hand climb')
  assert(rows.slice(1).every((p,i)=>Math.abs(p.pz-rows[i].pz)<68),'Unphysical vertical pop')
  assert(rows.at(-1).pz>1400&&rows.at(-1).feet>=2,'Did not finish standing on roof')
  if(form){
    const deck=Array.from(log.matchAll(/Roof stance (\d+) inset (\S+) toe (\S+) equipment (\S+)/g),a=>a.slice(1).map(Number))
    const finished=deck.filter(([f])=>f>=278)
    assert.equal(new Set(finished.map(p=>p[0])).size,11,'Missing roof geometry samples')
    const worst=deck.reduce((a,b)=>a[3]>b[3]?a:b)
    console.log('Roof clearance',finished.at(-1),'max penetration',worst[3],'at',worst[0])
    assert(finished.every(([,inset,toe])=>inset>88&&toe>0),'Standing astride the coping')
    assert(worst[3]<=1,'The leg surface entered the rooftop equipment')
    const pose=new Map(Array.from(log.matchAll(/Wall attitude (\d+) pitch (\S+) facing \S+ up (\S+) grip (\S+)/g),m=>[+m[1],m.slice(2).map(Number)]))
    // At 24 Hz a single step on the lip used to rotate the entire
    // body through 44 degrees, then reverse when a paw came free.
    const tipAngles=[]
    for(const [f,,,,,,,grip,,height] of rope) {
      const current=pose.get(f),last=pose.get(f-1)
      if(!current||!last||height<1200||grip<.5||current[1]<=.01)continue
      tipAngles.push(Math.abs(current[0]-last[0]))
    }
    assert(tipAngles.length>1&&Math.max(...tipAngles)<20,'Missing or abrupt shoulder roll at the roof')
    console.log('Largest shoulder rotation at the lip',Math.max(...tipAngles).toFixed(2),'degrees')
    const rail=Array.from(log.matchAll(/Mantle (\d+) phase \S+ clearance \S+ next 1/g),m=>pose.get(+m[1])).filter(p=>p&&p[2]>.92)
    assert(rail.every(([pitch,up])=>pitch>39&&up<.48),'Rolled onto an intermediate railing')
  }
  console.log('STREET CLIMB PASS',moving.length,'swing frames',wall.length,'grip frames',rows.at(-1).pz,'cm')
  process.exit(0)
}
if(log.includes('-StreetSnack')) {
  const feet=Array.from(log.matchAll(/Hatch feet (\d+) mass (\S+) fold (\S+) curl (\S+) plants (\d+) mask (\w+) speed (\S+)/g),
    m=>({shot:+m[1],kg:+m[2],fold:+m[3],curl:+m[4],plants:+m[5],mask:parseInt(m[6],16),speed:+m[7]})).filter(p=>p.shot>0)
  assert.equal(feet.length,288)
  const bite=feet.find(p=>p.kg>8)
  assert(bite&&feet[0].curl===1&&feet.at(-1).kg<15,'Expected a partial first meal')
  const opening=feet.filter(p=>p.shot>=bite.shot && p.shot<=bite.shot+14)
  const contacts=[6,7,8,9].map(index=>opening.find(p=>p.mask & (1<<index))?.shot)
  assert(contacts.every(Number.isFinite),'A foot failed to reach the road on release')
  assert(Math.abs(contacts[2]-contacts[3])>=2 && new Set(contacts).size>=3,
    'Hatchling needs distinct supporting steps across the rear hips, saw '+contacts)
  console.log('First planted frames',contacts)
  const after=feet.filter(p=>p.shot>=bite.shot+14)
  assert(after.every(p=>p.curl===0&&p.fold===0&&p.kg>8),'First meal left the legs tucked')
  const walk=after.filter(p=>p.speed>120&&p.plants>=2)
  assert(walk.length>=24&&new Set(walk.map(p=>p.mask)).size>=2,'No alternating stance at speed')
  assert.equal(walk.reduce((all,p)=>all|p.mask,0)&0x3c0,0x3c0,'Missing foot contact')
  assert(feet.at(-1).plants===4,'No four-foot stance after stopping')
  console.log('STREET PARTIAL MEAL PASS',feet.at(-1).kg,'kg',walk.length,'moving stances')
  process.exit(0)
}
const idle=rows.slice(0,26)
assert(idle.every(p=>delta(p.face,0)<.1),'Idle camera twisted body')
assert(delta(idle.at(-1).yaw,90)<.1&&Math.max(...idle.map(p=>p.pitch))>-2,'Missing orbit')
const taps=rows.filter(p=>p.jump)
assert.equal(taps.length,4)
function leap(p,rolling,glide) {
  const arc=rows.slice(p.shot-1,p.shot+21)
  const rise=Math.max(...arc.map(h=>h.pz))-p.pz
  const launch=Math.max(...arc.map(h=>h.vz))
  const web=Math.max(...arc.map(h=>h.web))
  console.log({shot:p.shot,rolling,rise:+rise.toFixed(1),launch,web})
  assert.equal(!!p.roll,rolling)
  assert(Math.hypot(p.vx,p.vy)>100&&Math.hypot(p.x,p.y)>.9,'Jump started at rest')
  assert(delta(Math.atan2(p.y,p.x)*180/Math.PI,p.yaw)<.2,'Forward input ignored camera heading')
  assert(rise>60&&launch>320,'No moving jump')
  if(glide) {
    // A landing bounce can send a closing cape up again. Measure
    // opening only on the uninterrupted rise after the actual push.
    const push=arc.findIndex(h=>h.vz>320)
    const apex=arc.findIndex((h,i)=>i>push&&h.vz<=0)
    const ascent=arc.slice(push,apex<0?arc.length:apex)
    assert(web>.85&&ascent.some(h=>h.web>.1),'Membrane failed to open on ascent at '+p.shot)
  } else assert.equal(web,0,'Tap opened membrane')
}
leap(taps[0],false,false)
leap(taps[1],true,true)
leap(taps[2],false,true)
assert(rows.slice(taps[3].shot-1,taps[3].shot+4).every(p=>!p.load),'Airborne press triggered a second jump')
// The first coast can end while the animal is still running. Once
// all four feet take load, at least one must keep carrying the body.
// Contact alone can include a toe that has yet to accept any weight.
const loaded=new Map()
for(const [,frame,leg,force] of log.matchAll(/Tread load (\d+) form 0 leg (\d+) wall 0 receiver \d+ newtons (\S+)/g)) {
  if(+force>0) loaded.set(+frame,(loaded.get(+frame)??0)|(1<<+leg))
}
const descent=rows.slice(taps[1].shot,taps[2].shot-1)
const falling=descent.findIndex(p=>p.vz<0&&!p.feet)
// Price the first neutral interval separately from the later pause
// to wind up a strike. A later four-foot stop cannot prove that the
// feet took weight or slowed the animal on the landing itself.
const neutral=descent.findIndex((p,i)=>i>=falling&&!p.x&&!p.y)
const steer=descent.findIndex((p,i)=>i>neutral&&(p.x||p.y))
assert(falling>=0&&neutral>=falling&&steer>neutral,'Missing coast and renewed steering after the glide')
const speedAt=i=>Math.hypot(descent[i].vx,descent[i].vy)
let touchdown,paidDrop=0,streak=0,brakingRun=0
for(let i=neutral;i<steer;i++) {
  const p=descent[i]
  if(!p.feet||!loaded.get(p.shot)) { streak=0; continue }
  touchdown??=i
  // Controls reads velocity before the same frame's tread forces.
  const drop=speedAt(i)-speedAt(i+1)
  paidDrop+=drop
  streak=drop>0?streak+1:0
  brakingRun=Math.max(brakingRun,streak)
}
assert(touchdown!==undefined,'No loaded contact in the first glide coast')
console.log('Glide coast',descent[neutral].shot,'to',descent[steer-1].shot,'first loaded',descent[touchdown].shot,
  'speed',speedAt(touchdown).toFixed(1),'to',speedAt(steer).toFixed(1),'cm/s, drop on loaded steps',paidDrop.toFixed(1),
  'consecutive loaded braking steps',brakingRun)
assert(speedAt(steer)<speedAt(touchdown)&&paidDrop>0&&brakingRun>=2,'No sustained loaded braking in the first glide coast')
const brake=descent.findIndex((p,i)=>i>falling&&p.feet===4&&loaded.get(p.shot)===15&&!p.x&&!p.y)
assert(falling>=0&&brake>falling,'Missing full support after the running glide')
const resume=descent.findIndex((p,i)=>i>brake&&(p.x||p.y))
assert(resume>brake,'Missing run after landing')
for(const p of descent.slice(brake,resume))
  assert(p.feet&&loaded.get(p.shot),'All feet unloaded during braking at '+p.shot)
console.log('Supported braking frames',resume-brake,'starting',descent[brake].shot,brake<steer?'in glide coast':'at later stop')
const corner=log.includes('-StreetCorner')
if(corner) {
  // A trapped fold can make a metre-long spike over many short
  // triangles. Check the actual silhouette after the last web draw.
  // Allow the grounded back half a radius beyond the core and one
  // full take-up stroke to settle before calling it a persistent snag.
  const tops=[...log.matchAll(/Tissue pose (\d+) hip .*? high (\S+) bend /g)].filter(m=>+m[1]>0)
  assert.equal(tops.length,frames,'Missing corner skin heights')
  let caught,hang=0
  for(const [i,[,shot,high]] of tops.entries()) {
    const {feet,web,pz,t}=rows[i],r=screen[i][4]
    assert(+shot===i+1&&Number.isFinite(+high)&&r>0,'Invalid skin height at '+shot)
    if(!feet||web||+high-pz<=1.5*r) caught=undefined
    else {
      caught??=t
      hang=Math.max(hang,t-caught)
      assert(t-caught<=1/2.54,'Back still caught after wing closure at '+shot)
    }
  }
  console.log('Longest grounded back snag',hang.toFixed(3),'seconds')
  // A trapped finger can outlive the exposed sleeve. The two banks
  // have at most 4.4 by 8.4 radii each, with up to 33 percent extra
  // reach while a landing loads one bank. Allow for rounded samples.
  const exposed=new Map([...log.matchAll(/Dorsal span (\d+) port \S+ starboard \S+ open (\S+) radius (\S+)/g)]
    .map(([,f,open,r])=>[+f,2*4.4*8.4*((+r+.005)/100)**2*1.33*(+open+.0005)]))
  const air=[...log.matchAll(/Sail pose (\d+) web \S+ area (\S+) vertical /g)].filter(m=>+m[1]>0)
  assert.equal(air.length,frames,'Missing aerodynamic samples')
  for(const [i,[,f,area]] of air.entries()){
    assert(+f===i+1&&+area>=0,'Invalid flight sample at '+f)
    assert(+area<=(exposed.get(+f)??0)+.000001,'Wing catches air beyond its exposed surface at '+f)
  }
  // A falling panel can cover the player even with a perfect projected margin.
  const sight=[...log.matchAll(/Orbit cover (\d+) masked (\d+)/g)].filter(m=>+m[1]>0)
  assert.equal(sight.length,frames,'Missing camera visibility samples')
  let hidden=0,longest=0
  for(const [index,[,f,count]] of sight.entries()) {
    assert.equal(+f,index+1)
    assert(+count<=9,'Invalid player coverage')
    hidden=+count>=5?hidden+1:0
    longest=Math.max(longest,hidden)
    assert(hidden<3,'Player hidden by foreground at frame '+f)
  }
  console.log('Longest foreground obstruction '+longest+' frames')
  // The bakery gives a clear shoulder lane. A stable upward mouse
  // aim must keep it through the lunge, including the first contact.
  const eyeHeights=new Map([...log.matchAll(/Orbit cover (\d+) masked \d+ eye V\([^)]*Z=([-.\d]+)\)/g)]
    .map(([,shot,z])=>[+shot,+z]))
  const winding=rows.findIndex(p=>p.charge>.95&&p.el>10&&delta(p.az,p.yaw)<3)
  assert(winding>=0,'Missing bakery windup')
  const sightHeld=rows[winding]
  let freeFrames=0,low=Infinity
  for(let i=winding;i<rows.length;i++) {
    const p=rows[i]
    if(delta(p.yaw,sightHeld.yaw)>.1||Math.abs(p.pitch-sightHeld.pitch)>.1) break
    if(!p.charge) freeFrames++
    const height=eyeHeights.get(p.shot)
    assert(Number.isFinite(height),'Missing eye height on frame '+p.shot)
    low=Math.min(low,height)
    assert(height>=p.pz-.25*screen[i][4],'Camera sank below the shoulder during the bakery punch on frame '+p.shot)
  }
  assert(freeFrames>=3,'Missing extension after the bakery windup')
  console.log('Lowest eye through the punch '+low.toFixed(2)+' cm')
  // During lock acquisition, a clear frame on either side of a falling
  // panel can hide a jump through the body. Compare the boom in camera
  // coordinates so player motion and the requested rotation cancel out.
  let largest=0
  for(let i=frames-20;i<frames;i++) {
    const [frame,x,y,z,r]=screen[i], [,a,b,c,prior]=screen[i-1]
    const jump=Math.hypot(x-a,y-b,z-c)
    assert(jump<r+prior,'Lock camera moved more than a body diameter at '+frame)
    largest=Math.max(largest,jump)
  }
  console.log('Largest lock boom change '+largest.toFixed(1)+' cm')
  // During this stationary acquisition the bus can hide the rival.
  // A turn out and back still moves the whole background even when
  // the final heading and individual camera steps are both legal.
  const acquire=eyes.slice(267,280)
  // A delayed shoulder change can slide the player across the picture
  // after the lock has stopped turning. This 24 Hz replay has no look
  // input here. Measure only clear steps, in the published lens frame.
  let shoulderRate=0
  for(let i=268;i<280;i++) {
    if(+sight[i-1][2]||+sight[i][2]||delta(eyes[i].yaw,eyes[i-1].yaw)>.2)continue
    const [frame,,side,,radius]=screen[i]
    const rate=24*Math.abs(side-screen[i-1][2])/radius
    assert(rate<4,'Shoulder jumped '+rate.toFixed(2)+' radii/s under a steady lock at '+frame)
    shoulderRate=Math.max(shoulderRate,rate)
  }
  console.log('Clear shoulder travel '+shoulderRate.toFixed(2)+' radii/s')
  const travel=acquire.slice(1).reduce((sum,eye,i)=>sum+delta(eye.yaw,acquire[i].yaw),0)
  const excess=Math.max(0,travel-delta(acquire.at(-1).yaw,acquire[0].yaw))
  const angularRadius=Math.max(...screen.slice(267,280).map(([,depth,,,r])=>Math.atan2(r,depth)*180/Math.PI))
  console.log('Extra lock travel '+excess.toFixed(2)+' degrees, player radius '+angularRadius.toFixed(2))
  assert(excess<=angularRadius,'Corner lock reversed by more than half the player radius')
}
const heading=corner?-90:-180
assert(rows.slice(161,183).some(p=>delta(p.yaw,heading)<.1&&delta(p.face,heading-90)<2&&
  (corner?p.x<-.95&&Math.abs(p.y)<.05:p.y>.95&&Math.abs(p.x)<.05)),'Left run did not rotate with the camera')
assert(rows.some(p=>p.charge>.95&&p.el>10&&delta(p.az,p.yaw)<3),'Mouse aim did not lift the strike')
assert(delta(rows[266].yaw,rows[276].yaw)>10&&delta(rows[282].yaw,rows[287].yaw)<.1,'Lock or release failed')
// The last Tab press returns control to the idle mouse. The visible
// lens can still trail target yaw when a bus crosses the sight line.
const handoff=rows[280]
assert(handoff.dx===0&&handoff.dy===0,'Unexpected mouse input during lock release')
const turn=delta(eyes[280].yaw,eyes[279].yaw)
assert(turn<=.02&&delta(handoff.yaw,eyes[279].yaw)<=.02,
  'Tab released to a different yaw from the visible camera by '+turn.toFixed(2)+' degrees')
console.log('Lock release yaw change',turn.toFixed(2),'degrees')
console.log('STREET CONTROLS PASS')

