// Check the walk, collision and fall in a real 24 Hz Breach replay.
import fs from 'node:fs'
import assert from 'node:assert/strict'
const file=process.argv[2]
assert(file,'Pass Breach.log recorded with -Mode Breach -Observe 1')
const log=fs.readFileSync(file,'utf8')
assert(log.includes('Breach torso crossed storefront') && log.includes('Breach crossed shop threshold'),
  'Missing high-energy storefront breach')

const fall=/Chest catch (\S+) pedestrian (\d+) other 0 speed (\S+) falling 1/.exec(log)
assert(fall && Number(fall[3])>300,'The running collision did not trigger a fall')
const transfer=/Falling transfer (\S+) speed (\S+) change (\S+) cm\/s/.exec(log.slice(fall.index))
assert(transfer && Number(transfer[1])-Number(fall[1])<=.29 &&
  Number(transfer[2])>0 && Number(transfer[3])<=1,'Failed to transfer the measured stride velocity to the skeleton')
const firstHit=Array.from(log.matchAll(/Limb hit (\S+) id (\d+) bone \d+ impulse speed (\S+) closing (\S+) arrest (\S+)/g))
  .find(x=>x[2]===fall[2] && Number(x[1])>=Number(transfer[1]))
assert(firstHit && Number(firstHit[5])<=Number(firstHit[4])+.1,'Arrest exceeds the normal approach speed')

// Either hand sweep can find this pair first. Keep both identities
// fixed so a different collision in the crowd cannot satisfy the test.
const strike=Array.from(log.matchAll(/(Shoulder|Hand) catch (\S+) pedestrian (\d+) other 1 speed (\S+) falling 0 peer (\d+)/g))
  .find(m=>(m[3]==='1'&&m[5]==='4')||(m[3]==='4'&&m[5]==='1'))
assert(strike && Number(strike[4])>90,'Missing glancing contact between pedestrians 1 and 4')
const time=Number(strike[2])
// A hand catch needs two actual poses in contact. The elbow should
// still bend, and the hand must come free before the next stride.
let hand
if(strike[1]==='Hand') {
  const grip=Array.from(log.matchAll(/Palm load (\S+) id (\d+) peer (\d+) contact (\S+) target (\S+) reach (\S+) gap (\S+)/g))
    .filter(m=>m[2]===strike[3]&&m[3]===strike[5]&&+m[1]>=time&&+m[1]<time+.21)
    .map(m=>({at:+m[1],reach:+m[6],gap:+m[7]}))
  assert(grip.length>=4&&grip[0].at===time,'Incomplete hand contact')
  assert(grip[1].at>time&&grip[1].at-time<.044,'Missing second contact frame')
  assert(grip.slice(0,2).every(p=>p.gap<3&&p.reach<.99),'The hand did not load with a bent elbow')
  assert(grip.at(-1).gap>=4,'Wrist failed to release')
  hand={initial:grip.slice(0,2),release:grip.at(-1)}
}
// Check displacement along the pre-impact bearing. A switch from sprint
// to walk on the contact tick used to pull the pelvis back by 12 cm.
const hips=Array.from(log.matchAll(/Shoe path (\S+) id 1 speed .+? hip (\S+) (\S+) .*? bearing (\S+)/g))
  .map(([,t,x,y,bearing])=>({t:+t,x:+x,y:+y,yaw:bearing*Math.PI/180}))
const i=hips.findIndex(p=>p.t===time)
assert(i>0 && time-hips[i-1].t<.044,'Missing approach pose')
function hipAdvance(frame) {
  const before=hips[frame-1],hit=hips[frame]
  assert(before&&hit&&hit.t-before.t>0&&hit.t-before.t<.044,'Missing reaction pose')
  const advance=(hit.x-before.x)*Math.cos(before.yaw)+(hit.y-before.y)*Math.sin(before.yaw)
  assert(advance>=-4,'Hip snapped back '+(-advance).toFixed(1)+' cm on contact')
  return +advance.toFixed(1)
}
const advanceCm=hipAdvance(i)
const people=[]
for(const id of ['1','4']) {
  const samples=Array.from(log.matchAll(/Recover (\S+) id (\d+) centre (\S+) pace (\S+) feet ([01]{2}) errors (\S+) (\S+)/g))
    .filter(x=>x[2]===id && Number(x[1])>=time && Number(x[1])<time+.49)
  assert(samples.length>=8,'Incomplete recovery for pedestrian '+id)
  assert(Number(samples[0][1])-time<.044,'Late response for pedestrian '+id)
  const supports=new Set(samples.map(x=>x[5]))
  const error=Math.max(...samples.map(x=>Math.max(Number(x[6]),Number(x[7]))))
  assert(error<2,'Planted shoe out of reach for pedestrian '+id)
  const firstPlant=samples.find(x=>x[5]!=='00' && x[5]!==samples[0][5])
  assert(firstPlant,'No corrective step for pedestrian '+id)
  const step=Math.round(1000*(Number(firstPlant[1])-time))
  assert(step<=380,'Late corrective step for pedestrian '+id)
  people.push({id,stepMs:step,errorCm:error,supports:[...supports]})
}
// The crossing needs an uninterrupted view from approach through
// the last recovery step. Yaw alone missed a 38-degree vertical cut.
const angles=Array.from(log.matchAll(/Lens motion \d+ time (\S+) pitch (\S+) yaw (\S+)/g))
  .map(([,t,p,y])=>({t:+t,p:+p,y:+y})).filter(a=>a.t>=time-.32&&a.t<=time+.6)
assert(angles.length>=21,'Missing camera samples at the crossing')
let pitchStep=0,yawStep=0
for(let j=1;j<angles.length;j++) {
  const a=angles[j-1],b=angles[j]
  assert(b.t-a.t>0&&b.t-a.t<.044,'Gap in contact recording')
  pitchStep=Math.max(pitchStep,Math.abs(b.p-a.p))
  yawStep=Math.max(yawStep,Math.abs((b.y-a.y+540)%360-180))
}
assert(pitchStep<=5&&yawStep<5.51&&angles.every(a=>Math.abs(a.p)<25),
  'Camera lost the pedestrian contact or the recovery step')
console.log(JSON.stringify({file,pitchStep:+pitchStep.toFixed(2),yawStep:+yawStep.toFixed(2),fall:Number(fall[1]),transferErrorCmS:Number(transfer[3]),contact:strike[1],hand,initiator:+strike[3],time,advanceCm,nextCm:hipAdvance(i+1),people}))
