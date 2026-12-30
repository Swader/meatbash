// Review the actual 24 Hz opening. Retain the full trajectory so a
// fast one-frame weight transfer cannot disappear into the average.
import fs from 'node:fs'
import assert from 'node:assert/strict'

const file=process.argv[2]
assert(file,'Pass Arrival.log recorded with -Mode Arrival -Observe 0')
const log=fs.readFileSync(file,'utf8')
const poses=[]
for(const line of log.split(/\r?\n/)) {
  const match=/Shoe path (\S+) id 0 speed (\S+) phase (\S+) feet ([01]{2}) hip (\S+) (\S+) (\S+) lean (\S+) left (\S+) (\S+) (\S+) right (\S+) (\S+) (\S+) width (\S+) knees (\S+)/.exec(line)
  if(!match) continue
  const values=match.slice(1).map(Number)
  assert(values.every(Number.isFinite),'Nonfinite pedestrian coordinates')
  const [time,speed,phase,,x,y,z,lean,,,leftZ,,,rightZ]=values
  const [width,knees]=values.slice(-2)
  const sole=/ reach (\S+) (\S+) roll (\S+) (\S+)/.exec(line)
  assert(sole&&sole.slice(1).map(Number).every(Number.isFinite),'Missing leg extension or sole roll at '+time)
  const [,left,right,pitchL,pitchR]=sole
  const bearing=Number(/ bearing (\S+)/.exec(line)?.[1])*Math.PI/180
  const turn=Number(/ turn (\S+)/.exec(line)?.[1])
  assert(Number.isFinite(bearing)&&Number.isFinite(turn),'Missing heading or turn at '+time)
  poses.push({time,speed,phase,contact:match[4],x,y,z,lean,width,knees,turn,
    bearing,shoes:[[values[8],values[9]],[values[11],values[12]]],
    ankles:[leftZ,rightZ],reach:[Number(left),Number(right)],roll:[Number(pitchL),Number(pitchR)]})
}
assert.equal(poses.length,288,'Missing pedestrian frames in the 12 second route')
// A running turn used to spend its last loaded frame sinking, then
// accelerate upwards after both boots left the pavement. Compare the
// last supported interval with the first free one. Hip samples round
// to 0.1 cm, so their second difference has up to 0.2 cm of error.
const takeoffs=[0,0]
let mostGain=-Infinity
const lateLift=[]
for(let i=2;i<poses.length;++i) {
  const prior=poses[i-2],toe=poses[i-1],air=poses[i]
  if(air.contact!=='00'||toe.contact!==prior.contact||
     !['10','01'].includes(toe.contact)||Math.min(prior.speed,toe.speed,air.speed)<=390)continue
  const side=toe.contact.indexOf('1')
  const rise=toe.z-prior.z,freeRise=air.z-toe.z
  ++takeoffs[side]
  mostGain=Math.max(mostGain,freeRise-rise)
  if(rise<=0||freeRise-rise>.2+1e-6)lateLift.push(air.time)
}
assert(takeoffs.every(n=>n>0),'Missing a running toe-off on either side')
console.log(JSON.stringify({takeoffs,mostGain:+mostGain.toFixed(2)}))
assert(!lateLift.length,'Hips must rise on the loaded boot before takeoff at '+lateLift.join(', '))
// The first look back should turn the upper body without a separate
// head or a crouch wide enough to strand the feet on either side.
const neck = Array.from(log.matchAll(/Posture (\S+) id 0 collar (\S+) twist (\S+) pitch (\S+) shield (\S+)/g),
  m=>m.slice(1).map(Number))
assert(neck.length===poses.length && neck.every((p,i)=>p.every(Number.isFinite)&&p[0]===poses[i].time),
  'Missing head or neck sample')
const collarGap=Math.max(...neck.map(p=>p[1]))
const neckTwist=Math.max(...neck.map(p=>Math.abs(p[2])))
const neckPitch=Math.max(...neck.map(p=>Math.abs(p[3])))
const halt=poses.findIndex(p=>p.speed<1)
assert(halt>0,'Missing initial halt')
const stopped=poses.slice(halt,poses.findIndex((p,i)=>i>halt&&p.speed>=25))
assert(stopped.length>5,'Missing look over shoulder')
const lowestHip=Math.min(...stopped.map(p=>p.z))
const kneeSpan=Math.max(...stopped.map(p=>p.knees))
const shoeSpan=Math.max(...stopped.map(p=>p.width))
console.log(JSON.stringify({collarGap,neckTwist,neckPitch,lowestHip,kneeSpan,shoeSpan}))
assert(collarGap<=2 && neckTwist<=49 && neckPitch<=20,'Head outside collar or turned too far')
assert(lowestHip>=70&&kneeSpan<=44&&shoeSpan<=39,'Runner sinks or splays knees during the first look')
// The root can rotate above a plant, but it cannot gain horizontal
// speed or steer between toe-off and the next heel strike.
const forces=Array.from(log.matchAll(/Traction (\S+) id 0 planted (\d) vx (\S+) vy (\S+) steer (\S+)/g),
  m=>m.slice(1).map(Number))
assert(forces.length===poses.length&&forces.flat().every(Number.isFinite),'Missing traction samples')
let flights=0,drift=0,cut=0
for(let i=1;i<forces.length;i++){
  const [time,ground,x,y,angle]=forces[i]
  const before=poses[i-1]
  assert(time===poses[i].time&&!!ground===(before.contact!=='00'),'Sole and traction disagree at '+time)
  if(ground){
    if(before.speed>190) cut=Math.max(cut,Math.abs(angle))
  }else{
    flights++
    drift=Math.max(drift,Math.hypot(x-forces[i-1][2],y-forces[i-1][3]))
  }
}
console.log(JSON.stringify({flights,drift,cut}))
assert(flights>25&&drift<.1&&cut>3,'Support the turn and preserve velocity in flight')
// Sample the rendered soles, including the outer edge of the boot.
// Check actual weight transfer at the first step from road to pavement.
const treads=Array.from(log.matchAll(/Sole gap (\S+) id 0 left (\S+) (\S+) (\S+) right (\S+) (\S+) (\S+)/g),
  m=>m.slice(1).map(Number))
assert(treads.length===poses.length&&treads.flat().every(Number.isFinite),'Missing tread samples')
let soleError=0,planted=0,crossing
for(const [i,[t,...feet]] of treads.entries()) {
  const p=poses[i]
  assert(t===p.time,'Missing skin update at '+p.time)
  for(const [b,k] of [[0,0],[1,3]]) {
    const gap=feet[k],low=feet[k+1],high=feet[k+2]
    assert(gap>=-1&&gap<110&&low<=high,'Sole through the ground or out of range at '+t)
    if(p.contact[b]==='1') {
      planted++
      soleError=Math.max(soleError,Math.abs(gap))
      if(!crossing&&low>8) {
        const last=poses.findIndex((v,j)=>j>i&&v.contact[b]==='0')-1
        assert(last>=i+2,'Brief contact on the first step up')
        const rise=poses[last].z-p.z
        const extension=poses[last].reach[b]-p.reach[b]
        crossing={time:t,foot:b,level:low,rise:+rise.toFixed(2),extension:+extension.toFixed(3)}
        assert(rise>3&&extension>.05,'The landing knee must extend to raise the hips')
      }
    }
  }
}
assert(soleError<=1&&crossing,'Lost the planted foot or missed the kerb')
// The rising kerb must not brake the pelvis while both feet are in air.
// The logged height and timestamp rounding allow a 10 cm/s residual.
const land=poses.findIndex(p=>p.time===crossing.time)
let toeOff=land
while(toeOff>0&&poses[toeOff-1].contact==='00') toeOff--
assert(toeOff>0&&land-toeOff>=3,'Missing flight before the kerb')
const vertical=i=>(poses[i].z-poses[i-1].z)/(poses[i].time-poses[i-1].time)
const loss=[]
for(let j=toeOff+1;j<land;j++){
  if(treads[j][2+3*crossing.foot]<8) continue
  const gravity=980*(poses[j].time-poses[j-2].time)*.5
  loss.push(vertical(j-1)-vertical(j)-gravity)
}
assert(loss.length>=2&&Math.max(...loss)<=10,'Kerb navigation cancelled airborne momentum')
console.log(JSON.stringify({planted,soleError,crossing,extraLoss:+Math.max(...loss).toFixed(2)}))

// Compare the final two airborne velocities on each step off the
// pavement. Only count a real drop between loaded shoes. A tread
// under the leading boot does not carry the runner before contact.
const fallLimit=Math.sqrt(2*980*.06*176)
let lastLevel, descentCount=0, braking=-Infinity
for(let j=3;j<poses.length;++j) {
  const b=poses[j].contact.indexOf('1')
  if(b<0) continue
  // A boot can overhang the kerb. Use the highest surface it loads.
  const level=treads[j][3+3*b],drop=lastLevel-level
  lastLevel=level
  if(!(drop>8&&drop<23)||poses[j-1].contact!=='00'||poses[j-2].contact!=='00') continue
  if(vertical(j-2)>=0||Math.min(treads[j-1][1],treads[j-1][4])<=1) continue
  ++descentCount
  const gravity=980*(poses[j-1].time-poses[j-3].time)*.5
  const descent=Math.min(fallLimit,gravity-vertical(j-2))
  braking=Math.max(braking,vertical(j-1)+descent)
}
assert(descentCount>0,'Missing airborne descent from the pavement')
console.log(JSON.stringify({descentCount,braking:+braking.toFixed(2)}))
assert(braking<=10,'Runner braked before either shoe reached the lower tread')

// The recovering shoe already clears the kerb on this stride. The
// height of the new slab must not be added to its full running lift.
const trailingBoot=1-crossing.foot
let flatRecovery=0,kerbRecovery=0
for(let j=1;j<land;j++){
  const p=poses[j],q=poses[j-1]
  if(p.contact[trailingBoot]!=='0'||q.contact[trailingBoot]!=='0') continue
  const climb=p.ankles[trailingBoot]-q.ankles[trailingBoot]
  if(j>toeOff) kerbRecovery=Math.max(kerbRecovery,climb)
  else if(p.speed>360&&treads[j][3+3*trailingBoot]<1&&treads[j-1][3+3*trailingBoot]<1)
    flatRecovery=Math.max(flatRecovery,climb)
}
console.log(JSON.stringify({flatRecovery:+flatRecovery.toFixed(2),kerbRecovery:+kerbRecovery.toFixed(2)}))
assert(flatRecovery>0&&kerbRecovery>0&&kerbRecovery<=flatRecovery+1,
  'The free boot gained a second vertical step over the kerb')

// Resolve lateral pelvis speed relative to the moving capsule on the
// first pivot out of a stop. A foot can stay still while the hip skates.
const pivot=poses.findIndex((p,i)=>i&&poses[i-1].speed<1&&poses[i-1].contact==='11'&&
  ['10','01'].includes(p.contact)&&Math.abs(p.turn)>45)
assert(pivot>0,'Missing loaded turn out of a stop')
const outside=poses[pivot].contact.indexOf('1')
let lateralSpeed=0,shoeGap=Infinity,pivotFrames=0
for(let i=pivot;i<poses.length&&poses[i].contact===poses[pivot].contact;i++){
  const p=poses[i],prior=poses[i-1],dt=p.time-prior.time
  const across=(x,y)=>(2*outside-1)*(y*Math.cos(p.bearing)-x*Math.sin(p.bearing))
  const speed=across((p.x-prior.x)/dt-forces[i][2],(p.y-prior.y)/dt-forces[i][3])
  lateralSpeed=Math.max(lateralSpeed,Math.abs(speed))
  shoeGap=Math.min(shoeGap,across(...p.shoes[outside])-across(p.x,p.y))
  pivotFrames++
}
console.log(JSON.stringify({pivotFrames,lateralSpeed:+lateralSpeed.toFixed(1),shoeGap:+shoeGap.toFixed(2)}))
assert(pivotFrames>=3&&lateralSpeed<95&&shoeGap>-1,'Outside shoe lost the hip during the pivot')
// During the handoff the outside hip advances past the planted toe.
// Check the actual boot lift as well as roll. A final drop at full
// extension makes the foot look flat even if the earlier pivot rolls.
const leavesPivot=poses.findIndex((p,i)=>i>pivot&&p.contact[outside]==='0')
assert(leavesPivot>pivot+1,'Missing outside toe release')
const exitBoot=poses[leavesPivot-1],beforeExit=poses[leavesPivot-2]
const pivotRoll=exitBoot.roll[outside]-beforeExit.roll[outside]
const pivotLift=exitBoot.ankles[outside]-beforeExit.ankles[outside]
console.log(JSON.stringify({exitBoot:exitBoot.time,pivotRoll:+pivotRoll.toFixed(3),pivotLift:+pivotLift.toFixed(2)}))
assert(exitBoot.speed>beforeExit.speed&&exitBoot.reach[outside]>beforeExit.reach[outside]&&
  pivotRoll>=0&&pivotLift>=0,'The outside heel settled as the runner pushed off the pivot')

// From the driving heel plant to opposite toe release, Jake's Launch
// keeps 26.2 cm of ankle width. PushOff goes from 25.8 to 24.8 cm.
// Check the fraction retained on this narrower street turn, and check
// that the outside boot opens away from the newly loaded foot.
const leaving=poses[leavesPivot]
const bootSpan=p=>(2*outside-1)*((p.shoes[outside][1]-p.shoes[1-outside][1])*Math.cos(leaving.bearing)-
  (p.shoes[outside][0]-p.shoes[1-outside][0])*Math.sin(leaving.bearing))
const opened=bootSpan(leaving)-bootSpan(exitBoot)
console.log(JSON.stringify({lastLoad:exitBoot.width,firstSwing:leaving.width,opened:+opened.toFixed(2)}))
assert(exitBoot.contact==='11'&&leaving.contact[1-outside]==='1'&&opened>0&&leaving.width>=.95*exitBoot.width,
  'The outside ankle swept in toward the supporting boot at pivot release')

// Follow the outside leg from its deepest bend to the handoff.
// The motion of the pelvis within the pose must not contribute more
// forward travel than the runner covers during this same push.
let loadedPivot=pivot
for(let i=pivot+1;i<leavesPivot;i++)
  if(poses[i].reach[outside]<poses[loadedPivot].reach[outside]) loadedPivot=i
const [,,vx,vy]=forces[leavesPivot-1]
const overShoe=poses[loadedPivot]
const pushTravel=poses.slice(loadedPivot+1,leavesPivot).reduce(
  (cm,p,k)=>cm+p.speed*(p.time-poses[loadedPivot+k].time),0)
const hipTravel=((exitBoot.x-overShoe.x)*vx+(exitBoot.y-overShoe.y)*vy)/Math.hypot(vx,vy)
console.log(JSON.stringify({pivotLoaded:overShoe.time,pushTravel:+pushTravel.toFixed(2),hipTravel:+hipTravel.toFixed(2)}))
assert(pushTravel>0&&hipTravel>0&&hipTravel-pushTravel<=pushTravel,
  'Pose motion outran the ground stroke while the outside boot was pushing off')
// The first new plant after the crouch must carry the body past
// the shoe. A jogging loop can lift the boot while it is still ahead
// of the hip, then pull it backwards in a single frame.
const pause=poses.findIndex(p=>p.speed<1)
const step=poses.findIndex((p,i)=>i>pause&&p.speed>40&&
  [0,1].some(b=>p.contact[b]==='1'&&poses[i-1].contact[b]==='0'))
assert(pause>=0&&step>pause,'Missing start after the defensive crouch')
const side=poses[step].contact[0]==='1'&&poses[step-1].contact[0]==='0'?0:1
const release=poses.findIndex((p,i)=>i>step&&p.contact[side]==='0')
assert(release>step+2,'No sustained initial push')
const start=poses[step],held=poses[release-1],free=poses[release]
function forward(p,b,x,y) {
  return Math.cos(p.bearing)*(p.shoes[b][0]-x)+Math.sin(p.bearing)*(p.shoes[b][1]-y)
}
const plant=forward(start,side,start.x,start.y),toe=forward(held,side,held.x,held.y)
const advance=forward(free,side,...held.shoes[side])
const other=1-side
const second=poses.findIndex((p,i)=>i>=release&&p.contact[other]==='1')
const lift=poses.findIndex((p,i)=>i>second&&p.contact[other]==='0')
assert(second>=release&&lift>second+2,'Missing second push after the turn')
// Measure the outside shoe in a fixed street direction, from the
// loaded pivot to its next heel strike. At the same 24 Hz phases the
// launch take changes its stride by at most 14.3% in one tick. Leave
// room for the longer sweep out of the street turn and boot roll.
const swingLeft=poses.slice(step,second+1).map(p=>forward(poses[second],other,...p.shoes[other]))
const swingTravel=swingLeft.slice(1).map((v,i)=>swingLeft[i]-v)
const swingChange=Math.max(...swingTravel.slice(1).map((v,i)=>Math.abs(v-swingTravel[i])))
const extentSwing=swingLeft[0]
console.log(JSON.stringify({swingCm:+extentSwing.toFixed(2),swingDelta:+swingChange.toFixed(2)}))
assert(swingTravel.length>=4&&extentSwing>0&&swingChange<=.20*extentSwing,
  'The outside boot caught up in one frame during the first push')
const last=poses[lift-1]
const secondToe=forward(last,other,last.x,last.y)
const secondAdvance=forward(poses[lift],other,...last.shoes[other])
const push=[held.reach[side],last.reach[other]],lean=[held.lean,last.lean]
console.log(JSON.stringify({step:start.time,release:free.time,side,plant,toe,advance,secondToe,secondAdvance,push,lean},
  (k,v)=>typeof v==='number'?Number(v.toFixed(2)):v))

// The first two loaded frames should carry the crouch forward.
const loaded=poses[step+2]
const across=forward(start,side,start.x,start.y)-forward(loaded,side,loaded.x,loaded.y)
const up=loaded.z-start.z
console.log(JSON.stringify({overBoot:+across.toFixed(2),lift:+up.toFixed(2)}))
assert(across>5&&up<.48*across&&push.every(v=>v>.93),
  'Rising before the first loaded step or failing to finish the push')
// Jake's first two loaded intervals cover 4.1 of the 7.5 cm
// descent before handoff. A runner who is already crouched has
// less travel left but must start taking weight on the new boot.
const bend=start.z-held.z
console.log(JSON.stringify({firstBend:+(-up).toFixed(2),throughPush:+bend.toFixed(2),reach:loaded.reach[side]}))
assert(bend>0&&-up>=.25*bend&&loaded.reach[side]<held.reach[side],
  'The loaded knee must start flexing before the other shoe comes through')
// A turning start should keep the arm opposite the driving leg
// behind the hip until the next knee comes through.
const departure=Array.from(log.matchAll(/Departure (\S+) id 0 turn (\d) phase (\S+) elbow (\S+) (\S+) wrist (\S+) (\S+) knee (\S+) (\S+)/g),m=>m.slice(1).map(Number))
assert(departure.length>8&&departure.flat().every(Number.isFinite),'Missing arm and knee drive')
const startArcs=Array.from(log.matchAll(/Launch turn (\S+) id 0 phase (\S+) turning (\d) weight (\S+) take (\S+) sockets (\S+)/g),m=>m.slice(1).map(Number))
const startTwist=startArcs.filter(([,phase,turn,weight])=>turn===1&&phase>=0&&phase<.69&&weight>.999)
assert(startTwist.length>=6&&startTwist.flat().every(Number.isFinite),'Missing loaded shoulder samples on departure')
const shareAtLaunch=startTwist.reduce((s,r)=>s+r[4]*r[5],0)/startTwist.reduce((s,r)=>s+r[4]**2,0)
console.log(JSON.stringify({launchSamples:startTwist.length,startShare:+shareAtLaunch.toFixed(3)}))
assert(shareAtLaunch>.15&&shareAtLaunch<.25,'The shoulders in the turning start must carry their share of the twist around the ribs')
// The upper arm on the rolling side drives back as the opposite
// heel catches. Jake's Launch boot rolls 0.22 rad by toe release.
// Check the actual hip-relative elbow and wrist on the loaded step,
// before the later drive below can hide an arm that started late.
const pivotCatch=departure.find(d=>d[0]===start.time)
assert(pivotCatch?.[1]===1&&start.contact[other]==='1'&&start.roll[other]>.21,
  'Missing turning start with the outside toe loaded at the first plant')
console.log(JSON.stringify({turnCatch:start.time,heelRoll:start.roll[other],
  elbow:pivotCatch[3+other],wrist:pivotCatch[5+other],oppositeWrist:pivotCatch[5+side]}))
assert(pivotCatch[3+other]<0&&pivotCatch[5+other]<0&&pivotCatch[5+side]>0,
  'The outside arm still hangs ahead of the hip at the first loaded heel catch')
// Jake's turning start continues driving the elbow and wrist back
// through toe-off. A freeze here is easy to miss at peak extension.
const atToe=departure.find(d=>d[0]===exitBoot.time)
const pastToe=departure.find(d=>d[0]===leaving.time)
assert(atToe?.[1]===1&&pastToe?.[1]===1&&pastToe[2]>atToe[2]&&pastToe[2]<.5&&
  leaving.speed>exitBoot.speed,'Missing drive through outside toe release')
const elbowPush=atToe[3+outside]-pastToe[3+outside]
const wristPush=atToe[5+outside]-pastToe[5+outside]
console.log(JSON.stringify({toeRelease:leaving.time,elbowPush:+elbowPush.toFixed(2),wristPush:+wristPush.toFixed(2)}))
assert(elbowPush>0&&wristPush>0,'The near elbow and wrist must keep driving back as the outside toe releases')
const drive=departure.filter(r=>r[0]>=held.time&&r[0]<=poses[second].time+.045)
// At the turning launch, both ankles should clear at least the
// hip socket span. The pelvis then has to pass the capsule centre
// toward the loaded shoe before that same heel leaves the street.
const balance=new Map(Array.from(log.matchAll(/Departure (\S+) id 0 turn 1 [^\r\n]* pelvis (\S+)/g),
  m=>[+m[1],+m[2]]))
const transfer=poses.slice(step,release).map(p=>balance.get(p.time)*(2*side-1))
console.log(JSON.stringify({driveBase:start.width,transfer}))
assert(start.width>=2*.06*176&&transfer.every(Number.isFinite)&&transfer[0]<0&&
  transfer.some((offset,i)=>offset>0&&poses[step+i].contact[other]==='0'),
  'The launch crowded the boots or left the hips over the released leg')
assert(drive.length>=3&&drive.every(r=>r[1]===1&&r[3+other]<-4&&r[5+other]<0&&
  r[5+side]>30&&r[7+other]>r[7+side]+12),'Losing the opposing elbow at the first push')
assert(departure.some(r=>r[0]>=poses[second].time&&r[0]<=poses[lift].time&&
  r[3+other]-r[3+side]>16&&r[7+side]-r[7+other]>20),
  'No reversal as the second leg drives')
console.log(JSON.stringify({contactFrames:drive.length,elbowBack:drive.map(r=>r[3+other]),wristBack:drive.map(r=>r[5+other])}))
// The fast run should fold the leg behind the body, with the heel
// high when the opposite foot lands. A plausible foot lock alone
// cannot catch an ankle path which shuffles close to the pavement.
const folds=[[],[]]
for(const b of [0,1]) {
  let phase=1,cycle=[]
  for(const p of poses){
    const t=(p.phase+.5*b)%1
    if(t<phase) {
      if(cycle.length>=12&&cycle.every(v=>v.speed>390)){
        const start=cycle.find(v=>v.contact[b]==='1')
        const peak=cycle.reduce((a,v)=>a.ankles[b]>v.ankles[b]?a:v)
        if(start) folds[b].push({lift:peak.ankles[b]-start.ankles[b],
          phase:(peak.phase+.5*b)%1,knee:Math.min(...cycle.map(v=>v.reach[b])),
          pitch:Math.max(...cycle.map(v=>v.lean))-Math.min(...cycle.map(v=>v.lean)),
          rise:Math.max(...cycle.map(v=>v.z))-Math.min(...cycle.map(v=>v.z)),
          lean:cycle.reduce((sum,v)=>sum+v.lean,0)/cycle.length})
      }
      cycle=[]
    }
    cycle.push(p)
    phase=t
  }
}
const folded=folds.map(steps=>steps.filter(v=>v.lift>34&&v.lift<58&&v.phase>.35&&v.phase<.65&&v.knee<.68).length)
const balanced=folds.map(steps=>steps.filter(v=>v.rise>=3&&v.rise<=8&&v.lean>=16&&v.lean<=26).length)
const pitching=folds.map(steps=>steps.filter(v=>v.pitch>=4&&v.pitch<=9).length)
const support=new Set()
const releases=[0,0],drives=[0,0]
let narrowest=Infinity,kneeGap=Infinity
let walkJump=0,runJump=0,flight=0,longest=0,peakPace=0,leanJump=0
let airborneSince,airSeconds=0
for(const [i,p] of poses.entries()){
  if(p.speed<180) {
    narrowest=Math.min(narrowest,p.width)
    kneeGap=Math.min(kneeGap,p.knees)
  }
  if(p.time<2.4) {
    support.add(p.contact)
    assert(p.contact!=='00','No supporting shoe during the walk or turn at '+p.time)
  }
  peakPace=Math.max(peakPace,p.speed)
  flight=p.contact==='00'?flight+1:0
  longest=Math.max(longest,flight)
  // Hit stop changes game time while the recorder keeps all 24
  // pictures per second. Measure from toe-off to the next landing,
  // including the last interval even if the replay ends in flight.
  if(flight===1) airborneSince=p.time
  if(airborneSince!==undefined){
    const end=p.time+(flight&&i===poses.length-1 ? 1/24 : 0)
    airSeconds=Math.max(airSeconds,end-airborneSince)
    if(!flight) airborneSince=undefined
  }
  if(!i) continue
  const prev=poses[i-1]
  assert(p.time>prev.time&&p.time-prev.time<=.043,'Gap at '+p.time)
  // Compare the loaded leg with the last supported sample, before
  // a free ankle can extend in the air and give a false positive.
  if(i>=3&&p.speed>390&&poses[i-3].speed>390) for(const b of [0,1]) {
    const load=poses[i-3]
    if(p.contact[b]==='1'||prev.contact[b]==='0'||load.contact[b]==='0')continue
    releases[b]++
    if(prev.reach[b]-load.reach[b]>.04&&prev.roll[b]>.34)drives[b]++
  }
  const rise=Math.abs(p.z-prev.z)
  if(p.time<2.4) walkJump=Math.max(walkJump,rise)
  else runJump=Math.max(runJump,rise)
  if(p.speed>390&&prev.speed>390) leanJump=Math.max(leanJump,Math.abs(p.lean-prev.lean))
}
console.log(JSON.stringify({file,samples:poses.length,peakPace,walkJump,runJump,leanJump,longest,airMs:1000*airSeconds,narrowest,kneeGap,releases,drives,cycles:folds.map(steps=>steps.length),folded,balanced,pitching},(k,v)=>
  typeof v==='number'?Number(v.toFixed(2)):v))
assert(support.has('01')&&support.has('10'),'The two feet did not alternate in support')
assert(peakPace>390&&longest>0,'Missing sprint or flight')
assert(longest<=5,'Aerial phase exceeds five frames')
assert(airSeconds<=5/24,'Aerial phase exceeds five 24 Hz simulation intervals')
assert(walkJump<=5&&runJump<=7,'Abrupt vertical transfer at the hip')
assert(narrowest>=7&&kneeGap>=12,'The feet or knees close across each other while turning')
for(const b of [0,1]) assert(releases[b]>=8&&drives[b]>=.8*releases[b],
  'The leg must extend over a rolling sole before release')
for(const b of [0,1]) assert(folds[b].length>=6&&folded[b]>=.8*folds[b].length,
  'The trailing leg must fold through the middle of the running cycle')

// A complete running stride in this flat street crossing should
// keep driving forward without a second bounce on top of the take.
for(const b of [0,1]) assert(balanced[b]>=.8*folds[b].length,
  'Excessive hip motion or lost forward lean during the escape')

// The sprint take opens through about six degrees. A constant
// forward bend still meets the average lean and height bounds.
assert(leanJump<5,'The shoulders pitched abruptly in a single frame')
for(const b of [0,1]) assert(pitching[b]>=.8*folds[b].length,
  'The back must open and close through each sprint cycle')

// Compare shoulder travel to hip rotation in the moving body frame.
// A late chest can reach the right angle on every step and still
// move out of time with the supporting leg.
const arms=new Map()
for(const m of log.matchAll(/Arm path (\S+) id 0 phase (\S+) hip (\S+) chest (\S+) take (\S+) shoulder (\S+) elbow (\S+) hand (\S+) (\S+) ribs (\S+)/g)) {
  const values=m.slice(1).map(Number)
  assert(values.every(Number.isFinite),'Nonfinite upper body coordinates')
  const [time,phase,hip,chest,take,shoulder,elbow,hand,height,ribs]=values
  arms.set(time,{phase,hip,chest,take,shoulder,elbow,hand,height,ribs})
}
const running=poses.filter(p=>p.speed>390).map(p=>{
  const sample=arms.get(p.time)
  assert(sample&&sample.phase===p.phase,'Missing synchronized arm pose at '+p.time)
  return sample
})
function extent(key) {
  const values=running.map(p=>p[key])
  return Math.max(...values)-Math.min(...values)
}
const angleError=Math.sqrt(running.reduce((sum,p)=>sum+(p.chest-p.take)**2,0)/running.length)
const axis=(a,b)=>running.reduce((sum,p)=>sum+p[a]*p[b],0)
const opposing=axis('hip','chest')/Math.sqrt(axis('chest','chest')*axis('hip','hip'))
const ranges=Object.fromEntries(['hip','chest','shoulder','elbow','hand','height'].map(k=>[k,extent(k)]))
console.log(JSON.stringify({running:running.length,angleError,opposing,...ranges},(k,v)=>
  typeof v==='number'?Number(v.toFixed(3)):v))
// Sample the mesh submitted to the renderer. The belt and the sleeve
// must separate in the opposite direction even under a loose coat.
const cloth=new Map()
for(const x of log.matchAll(/Cloth (\S+) id 0 belt (\S+) back (\S+) sleeve (\S+)/g)) {
  const values=x.slice(1).map(Number)
  assert(values.every(Number.isFinite),'Nonfinite jacket pose')
  cloth.set(values[0],values.slice(1))
}
// The socket angle is relative to the ribs. It can pass while the
// actual jacket stands still. In PushOff the high sleeve continues
// forward in yaw as the trailing toe leaves, then reverses while
// the second driving boot is still down. Use the same garment bands
// for both steps, measuring changes so the bind shape cancels.
const jacket=p=>cloth.get(p.time)
const loadedCoat=poses.slice(step,release)
assert(loadedCoat.every(jacket)&&jacket(last),'Missing loaded jacket samples')
const pushYaw=p=>(2*outside-1)*(jacket(p)[2]-jacket(exitBoot)[2])
const peakYaw=Math.max(...loadedCoat.map(pushYaw))
const beltTravel=(2*outside-1)*(jacket(last)[0]-jacket(exitBoot)[0])
console.log(JSON.stringify({sleeveRelease:+pushYaw(leaving).toFixed(2),sleevePeak:+peakYaw.toFixed(2),
  sleeveReturn:+pushYaw(last).toFixed(2),beltTravel:+beltTravel.toFixed(2)}))
assert(pushYaw(leaving)>0&&peakYaw>pushYaw(leaving)&&pushYaw(last)<0&&beltTravel>0,
  'The jacket must turn through toe-off and reverse against the hem during the second push')
const fabric=poses.filter(p=>p.speed>390).map(p=>cloth.get(p.time))
assert(fabric.every(Boolean),'Missing rendered jacket sample')
const [belt,back,sleeve]=[0,1,2].map(k=>{
  const avg=fabric.reduce((s,v)=>s+v[k],0)/fabric.length
  return fabric.map(v=>v[k]-avg)
})
const range=a=>Math.max(...a)-Math.min(...a)
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0)
const twist=dot(belt,sleeve)/Math.sqrt(dot(belt,belt)*dot(sleeve,sleeve))
console.log(JSON.stringify({belt:range(belt),back:range(back),sleeve:range(sleeve),twist},
  (k,v)=>typeof v==='number'?Number(v.toFixed(2)):v))
assert(twist<-.9&&range(belt)>15&&range(sleeve)>24&&range(back)>6&&range(back)<range(sleeve),
  'The hem should follow the hips and the upper back should turn with the shoulders')
assert(angleError<3&&opposing<-.93,'The chest must turn with the stride, opposite the hips')
assert(ranges.hip>20&&ranges.chest>24&&ranges.chest<37,'Missing or excessive shoulder and pelvic rotation')
assert(ranges.shoulder>8&&ranges.elbow>27&&ranges.hand>38&&ranges.height>12,
  'The arm must swing from the shoulder and fold as it comes forward')
// In the two running takes the shoulder sockets carry about 18% of
// the hip-to-shoulder turn beyond Spine2. Allow for the lifted shoulder
// on a bank. A rigid torso still passes the opposing hip check above.
const arc=running.map(p=>p.chest-p.ribs)
const takeTurn=running.map(p=>p.take-p.hip)
const share=dot(arc,takeTurn)/dot(takeTurn,takeTurn)
console.log(JSON.stringify({shoulderShare:+share.toFixed(3),shoulderArc:+range(arc).toFixed(2)}))
assert(share>.11&&share<.27&&Math.min(...arc)<-3&&Math.max(...arc)>3,
  'Both shoulders must travel around the ribs in phase with the opposite hip')
// The stationary rival is already visible down the street before
// combat begins. Require an actual glance and an evasive turn.
const threat=Array.from(log.matchAll(/Glance (\S+) id 0 range (\S+) angle (\S+) gaze (\S+) shoulder (\S+) rival 1/g),
  m=>m.slice(1).map(Number))
assert(threat.length>=5&&threat.flat().every(Number.isFinite),'No response to the second monster')
const headings=new Map(poses.map(p=>[p.time,p.bearing]))
const glance=threat.reduce((a,b)=>Math.abs(a[3])>Math.abs(b[3])?a:b)
const turn=Math.abs(headings.get(glance[0])-headings.get(threat[0][0]))
const turnDeg=Math.acos(Math.cos(turn))*180/Math.PI
assert(glance[2]*glance[3]>0&&Math.abs(glance[3])>23&&turnDeg>28&&
  Math.min(...threat.map(x=>x[1]))>320,'The runner must look at the rival and turn before reaching it')
const hands=Array.from(log.matchAll(/Wrists (\S+) id 0 left (\S+) right (\S+)/g),m=>m.slice(1).map(Number))
assert(hands.length===poses.length&&hands.every(([time,l,r],i)=>time===poses[i].time&&
  Math.min(l,r)>=0&&Math.max(l,r)<49),'Lost a hand sample or exceeded the wrist arc')
const wrists=[1,2].map(b=>hands.filter((v,i)=>poses[i].speed>390).map(v=>v[b]))
assert(wrists.every(w=>range(w)>10&&w.filter(t=>t>=9&&t<=30).length>=.86*w.length),
  'Running hands must articulate independently of the forearms')
console.log(JSON.stringify({detected:threat[0][0],gaze:glance[3],turn:+turnDeg.toFixed(1),wristArc:wrists.map(w=>+range(w).toFixed(2))}))
assert(plant> -12&&plant<15&&toe> -45&&toe< -12&&advance> -5&&advance<16,
  'The first support must pass under the hip without a backward drag or a sudden forward jump')
assert(secondToe> -45&&secondToe< -12&&secondAdvance> -5&&secondAdvance<16,
  'The second foot must finish driving under load before the sprint takes over')
assert(push.every(v=>v>.90&&v<=1.01)&&lean.every(v=>v>21&&v<35),
  'Drive through both loaded legs before rising out of the start')

