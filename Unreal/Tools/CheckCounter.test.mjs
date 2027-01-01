import {after,test} from 'node:test'
import assert from 'node:assert/strict'
import {spawnSync} from 'node:child_process'
import {join} from 'node:path'
import {tmpdir} from 'node:os'
import fs from 'node:fs'

const dir=fs.mkdtempSync(join(tmpdir(),'counter-'))
const path=join(dir,'Counter.log')
after(()=>{fs.unlinkSync(path);fs.rmdirSync(dir)})
const frames=20*24
const trace=[
  'Fighter bounds 0.62 player 0.2 0.5 rival 0.6 0.8',
  'Vertical bounds 0.62 player 0.1 0.9 rival 0.2 0.8',
  'Loaded muscle brute 0.62 inward faces 0 of 12540',
  'Counter dodge 0.583 grounded 1',
  ...Array.from({length:frames},(_,i)=>
    `Foot bulk ${i+1} mask 9 cut 0 ratios 1.006 1.014 1.012 0.985`),
  'Wrist caught at 0.667',
  'Pivot foot 0.681 pad 8 leg N V(Z=280.00)',
  'Wrist compression 0.695 load 0.742 indent 1.48 cm',
  'Wrist released at 0.945 arc 59.7 deg speed 1109.6',
  'Counter slam into vehicle at 1.153 work 5940.1 J arrest 995.0',
  ...Array.from({length:frames},(_,i)=>
    `Final edge ${i+1} initial 80 proposed 3 delivered 3 a 48 b 13 bone 9 holder None finish other`),
  ...Array.from({length:frames-1},(_,i)=>
    `Lens motion ${50+i} time ${((i+2)/24).toFixed(3)} pitch -18 yaw ${i<173?179:-179} boom 512`)
].join('\n')

function run(log) {
  fs.writeFileSync(path,log)
  const {status,stderr,stdout,error}=spawnSync(process.execPath,[join(import.meta.dirname,'Counter.mjs'),'--check',path],{encoding:'utf8'})
  if(error) throw error
  return {status,stderr,report:JSON.parse(stdout)}
}
test('a folded paw can spread across debris while every skin edge stays short',()=>{
  const bad=run(trace.replace('147 mask 9 cut 0 ratios 1.006','147 mask 9 cut 0 ratios 9.353'))
  assert.equal(bad.status,1)
  assert.match(bad.stderr,/paw spread above twice rest at f147 leg 0 ratio 9.353/)
  const missing=run(trace.replace(/Foot bulk 480 [^\n]*\n/,''))
  assert.equal(missing.status,1)
  assert.match(missing.stderr,/expected 480 paw samples, got 479/)
  assert.equal(run(trace).status,0)
})
test('the bus turn cannot stack the fighters through a caught wrist',()=>{
  const frame=(t,x,y)=>`Fighter bounds ${t} player 0.3 0.7 rival ${x} 0.8\nVertical bounds ${t} player 0.3 0.9 rival 0.2 ${y}`
  const crossed=frame(.7,.4,.6)
  const add=next=>run([trace,crossed,next].join('\n'))
  const bad=add(frame(.75,.4,.6))
  assert.equal(bad.status,1)
  assert.match(bad.stderr,/stacked the fighters/)
  assert.equal(bad.report.gripView[0].stackedAt,.75)
  assert.equal(add(frame(.75,.64,.6)).status,0)
  assert.equal(add(frame(.75,.4,.31)).status,0)
  assert.equal(add(frame(.945,.4,.6)).status,0)
})
test('a free forefoot cannot drop with its hip across a level catch',()=>{
  const flight=[
    trace,
    '[100]LogTemp: Display: Miss step 2.150 power 1.000 foot 1 travel 39.60 duration 0.296 lean 1.632',
    ...[0,1].flatMap(i=>[
      '['+(100+i)+']LogTemp: Display: Foreleg 1 frame '+(52+i)+' ground Road height 0.0 N 1.00 ankle V(0) knee V(0) hip V(Z='+(i?68.96:83.63)+')',
      'Strike support '+(52+i)+' speed 156.4, 2 planted, sole clearance cm 1.2 '+(i?2.9:17.5)+' 9.3 1.9'
    ])
  ].join('\n')
  const bad=run(flight)
  assert.deepEqual(bad.report.missDrops,[{frame:53,leg:1,hipCm:14.7,soleCm:14.6}])
  assert.equal(bad.status,1)
  assert.match(bad.stderr,/free foreleg with the hip at frame 53/)
  for(const sample of [flight.replace('53 mask 9','53 mask 11'),flight.replace('53 ground Road','53 ground Step'),
    flight.replace('clearance cm 1.2 17.5','clearance cm 1.2 8.6'),flight.replace('68.96','79.01'),flight.replace('foot 1','foot 0')]) {
    const good=run(sample)
    assert.equal(good.status,0,good.stderr)
  }
})
test('check the elbow contour after unloading and before the hand folds into the shoulder',()=>{
  const shape='Stroke shape 3.400 brute contact 1 pressure 0.00 length 130 elbow 34 upper 40 joint 32 lower 40 wrist 38'
  const swollen=shape.replace('joint 32','joint 44')
  const good=run([trace,shape,swollen.replace('length 130','length 60'),
    swollen.replace('pressure 0.00','pressure 0.57'),swollen.replace('contact 1','contact 0')].join('\n'))
  assert.equal(good.status,0,good.stderr)
  assert.deepEqual(good.report.foldedArm,{samples:1,widestRatio:0.8})
  const bad=run([trace,swollen].join('\n'))
  assert.equal(bad.status,1)
  assert.match(bad.stderr,/lost the elbow contour/)
})
test('measure held lock through the handoff using each actual simulation step',()=>{
  const {status,report,stderr}=run([trace,
    'Traffic sight 0.000 hidden 0 lockDt 0.042 distant 0 duel 1',
    'Traffic sight 9.040 hidden 0 lockDt 0.040 distant 0 duel 1',
    'Traffic sight 9.070 hidden 1 lockDt 0.030 distant 1 duel 1',
    'Traffic sight 9.090 hidden 3 lockDt 0.020 distant 1 duel 0',
  ].join('\n'))
  assert.equal(status,0,stderr)
  assert.deepEqual(report.lock,{samples:3,seconds:.09,distantSeconds:.05,distantDuelSeconds:.03})
  assert.equal(report.traffic.obscured,1)
  assert.equal(run(trace).report.lock,null)
})
test('count a complete vehicle screen only at matched shoulder and trunk samples',()=>{
  const poses=[[3,3],[3,3],[3,2],[2,3],[3,null],[3,3],[3,3],[0,3]]
  const seen=poses.flatMap(([shoulder,trunk],i)=>{
    const at=(7+i/24).toFixed(3)
    const head='Traffic sight '+at+' hidden '+shoulder
    return trunk===null?[head]:[head,'Traffic trunk '+at+' hidden '+trunk+' approaching 1']
  })
  const {status,report,stderr}=run(trace+'\n'+seen.join('\n'))
  assert.equal(status,0,stderr)
  assert.deepEqual(report.vehicleScreen,{paired:7,hidden:4,longest:{start:7,end:7.042,span:.042}})
  assert.equal(run(trace).report.vehicleScreen,null)
  assert.deepEqual(report.rivalView,{majorityBlocked:6,longest:{start:7,end:7.125,span:.125},lowestPitch:-18})
  const dip=trace.replace('time 7.042 pitch -18','time 7.042 pitch -27')
    .replace('time 7.292 pitch -18','time 7.292 pitch -31')
  const paired=run([dip,...seen].join('\n'))
  assert.equal(paired.status,0,paired.stderr)
  assert.equal(paired.report.rivalView.lowestPitch,-27)
  assert.equal(run(trace).report.rivalView,null)
})
test('an immediate parry needs both arms on contact and during recoil',()=>{
  const hands=[6.07,6.084,6.098,6.14,6.18].flatMap(t=>['player','rival'].map(who=>
    'Arm path '+t+' '+who+' 0,0,500 1,1,500 2,2,500 3,3,500 4,4,500'))
  const hit=trace+'\nPalm deflection 6.070 opening 186.1 cm pad 51.6 cm slip 147.0 cm/s\n'
  const {status,report,stderr}=run(hit+hands.join('\n'))
  assert.equal(status,0,stderr)
  assert.deepEqual(report.deflections,[{time:6.07,gapCm:186.1,contact:true,sharedFrames:5}])
  for(const missing of [hands.slice(1),hands.slice(0,4)]) {
    const failure=run(hit+missing.join('\n'))
    assert.equal(failure.status,1)
    assert.match(failure.stderr,/lost a recoiling arm/)
  }
})
test('measure both wrists and count half return only after maximum reach',()=>{
  const moving=(t,who,d)=>'Arm path '+t+' '+who+[0,1,2,3,4].map(i=>' '+[720,405,500+i*d]).join('')
  const frames=['Strike seated on brute vertex 84 at 7.000',moving(7,'player',20),
    moving(7,'rival',15),moving(7.10,'rival',60),moving(7.24,'rival',28)]
  const {status,report,stderr}=run([trace,...frames].join('\n'))
  assert.equal(status,0,stderr)
  const [hit]=report.strikes
  assert.equal(hit.skin,'brute')
  assert.equal(hit.player.reach,80)
  assert.equal(hit.rival.reach,240)
  assert.equal(hit.rival.halfReturnSeconds,.24)
})
test('a long natural seam cannot hide a shorter stretched fibre',()=>{
  const growing=Array.from({length:frames},(_,i)=>
    'Fibre growth '+(i+1)+' cm '+(i===23?'50.0000':'0.0000')+' a 54 b 47')
  const fault=run([trace,...growing].join('\n'))
  assert.equal(fault.status,1)
  assert.match(fault.stderr,/stretched a fibre.*24/)
  growing.splice(23,1)
  assert.match(run([trace,...growing].join('\n')).stderr,/missing or invalid fibre/)
})
test('count a passing bus only when it covers most of the opponent',()=>{
  const sight=[2,2,3,1,2,0,2].map((n,i)=>'Traffic sight '+(8+i/24).toFixed(3)+' hidden '+n)
  const {status,report,stderr}=run([trace,...sight].join('\n'))
  assert.equal(status,0,stderr)
  assert.deepEqual(report.traffic,{samples:7,obscured:5,longest:{start:8,end:8.083,span:.083}})
})
test('turn across the yaw seam keeps the second throw in view',()=>{
  const {status,report,stderr}=run(trace)
  assert.equal(status,0,stderr)
  assert.equal(report.camera.worstYaw,2)
})
for(const [name,match,replacement,reason] of [
  ['one-frame tear','edge 170 initial 80 proposed 3 delivered 3','edge 170 initial 80 proposed 3 delivered 2268',/stretched the skin.*170/],
  ['missing edge replaced with a duplicate','edge 170 initial','edge 169 initial',/one skin edge sample/],
  ['bus cuts across the second throw','yaw -179','yaw 2',/cut at frame 174/],
  ['a straight retraction hides the duel',/(motion 277 .*boom )512/,(_,prefix)=>prefix+'112',/boom cut at frame 228/],
  ['a straight outward jump hides the duel',/(motion 277 .*boom )512/,(_,prefix)=>prefix+'1232.1',/boom cut at frame 228/],
  ['vertical snap after the slam',/(motion 223 .*pitch )-18/,(_,prefix)=>prefix+'15',/cut at frame 174/],
  ['missing sample hides the cut',/Lens motion 223 .*\n/,'',/continuous camera/],
  ['lead foot taps without rear support','pad 8','pad 6',/supported dodge/],
  ['brace cancels the normal load','Z=280.00)','Z=280.00)\nPivot foot 0.681 pad 8 brace N V(Z=-280.00)',/supported dodge/],
  ['unloaded fingers','indent 1.48','indent 0.00',/loaded grip/],
  ['impact precedes release','at 1.153 work','at 0.865 work',/throw arrested/],
  ['missed throw followed by a second catch','Counter slam','Wrist caught at 1.110\nCounter slam',/throw arrested/],
]) test(name,()=>{
  const {status,stderr}=run(trace.replace(match,replacement))
  assert.equal(status,1)
  assert.match(stderr,reason)
})
