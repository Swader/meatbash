import test from 'node:test'
import assert from 'node:assert/strict'
import {execFileSync} from 'node:child_process'
import {mkdtempSync,writeFileSync,unlinkSync,rmdirSync} from 'node:fs'
import {tmpdir} from 'node:os'
import {join} from 'node:path'
import {fileURLToPath} from 'node:url'

const checker=fileURLToPath(new URL('./CheckClearance.mjs',import.meta.url))
function run(log) {
  const dir=mkdtempSync(join(tmpdir(),'mb-clearance-'))
  const path=join(dir,'trace.log')
  writeFileSync(path,log)
  try {return execFileSync(process.execPath,[checker,path],{encoding:'utf8',stdio:'pipe'})}
  finally {unlinkSync(path);rmdirSync(dir)}
}
const clean=['-StreetStriderClimb -StreetLimbSweep','Limb sweep 0 initial pose']
for(let f=1;f<=288;f++){
  clean.push('Contact audit '+f+' body 28210 limbs 1',
    'Mantle motion '+f+' previous 43000 current 43000 limbs 14624 trunk 43000',
    'Limb sweep '+f+' faces 57624 hulls 4 skipped 1 candidates 5 samples 33 crossings 0',
    'Skin sweep '+f+' previous '+(f-1)+' triangles 43000')
}
const trace=clean.join('\n')
test('the approach to the flight retains every warmup face and stroke',()=>{
  const flight=trace.replace('Limb sweep 0 initial pose',[
    'Limb sweep -2 initial pose',
    ...[-1,0].flatMap(f=>[
      'Mantle motion '+f+' previous 43000 current 43000 limbs 14624 trunk 43000',
      'Limb sweep '+f+' faces 57624 hulls 4 skipped 1 candidates 5 samples 33 crossings 0',
      'Skin sweep '+f+' previous '+(f-1)+' triangles 43000'
    ])
  ].join('\n'))
  assert.match(run(flight),/290 limb sweeps/)
  assert.throws(()=>run(flight.replace('Skin sweep -1 previous -2','Skin sweep -1 previous -3')),/Stale skin sweep/)
  assert.throws(()=>run(flight.replace('Mantle motion -1 previous 43000','Mantle motion -1 previous 42000')),/Missing common torso faces/)
})
test('complete limb sweep discloses skipped receivers',()=>{
  assert.match(run(trace),/288 limb sweeps, 9504 triangle samples, 288 moving/)
})
const history=trace.replace(/Limb sweep (\d+) faces/g,'Limb receiver $1 skipped steel surface iron slot -1 reason new or reshaped\nLimb edge $1 leg 1 section 0 triangle 22 length 32 radius 88\nLimb sweep $1 faces')
test('moving bodies need history or an explicit geometry change',()=>{
  assert.match(run(history),/largest skin edge/)
  assert.throws(()=>run(history.replace('new or reshaped','unregistered')),/outside the motion registry/)
  assert.throws(()=>run(history.replace('skipped steel','moving steel')),/Incomplete coverage/)
  assert.throws(()=>run(history+'\nLimb receiver 3 missing moving hull'),/Missing receiver history/)
})
test('a stretched triangle fails even if the ankle and toe cleared the obstacle',()=>{
  assert.throws(()=>run(history.replace('length 32','length 120')),/triangle stretched/)
  assert.throws(()=>run(history.replace(/Limb edge 203 .+/,' ')),/Incomplete edge/)
})
test('six separate legs also require the entire mantle between frames',()=>{
  assert.throws(()=>run(trace.replace(/Mantle motion 27 .+/,' ')),/Missing torso motion/)
  assert.throws(()=>run(trace.replace('trunk 43000','trunk 42999')),/Missing common torso/)
  assert.throws(()=>run(trace.replace('faces 57624','faces 14624')),/Incomplete body and limb/)
  assert.throws(()=>run(trace.replace('motion 4 previous 43000','motion 4 previous 44000')),/Stale torso pose/)
  const hit=trace.replace('crossings 0','crossings 1\nLimb transit 1 leg 6 section 2 triangle 9 phi_cm -0.75')
  assert.throws(()=>run(hit),/1 crossings Limb transit/)
})
test('clean poses cannot hide a swept crossing',()=>{
  const hit=trace.replace('crossings 0','crossings 1\nLimb transit 1 leg 0 section 1 triangle 12 phi_cm -2.32')
  assert.throws(()=>run(hit),/1 crossings Limb transit/)
})
test('a missing interval, duplicate frame or omitted witness fails',()=>{
  assert.throws(()=>run(trace.replace(/Limb sweep 129 .+/,' ')),/Missing limb motion/)
  assert.throws(()=>run(trace.replace('sweep 129 ','sweep 128 ')),/Invalid limb sample/)
  assert.throws(()=>run(trace.replace('crossings 0','crossings 1')),/Incomplete limb crossing evidence/)
})

// The shoulder opens at 45, closes at 130. The whole stable face
// prefix, including all four soles, must still be measured on both.
const padTrace=['-StreetControls -StreetLeap -StreetLimbSweep','Limb sweep 0 initial pose']
for(let f=1;f<=288;f++){
  const previous=f>45&&f<=130?46416:49000,current=f>=45&&f<130?46416:49000
  const n=Math.min(previous,current)
  const regions=n===49000?'6242 6760 4570 4523 trunk 22660':'6242 6667 4570 4523 trunk 20169'
  padTrace.push('Contact audit '+f+' body 31766 limbs 0',
    'Pad motion '+f+' previous '+previous+' current '+current+' soles 1239 1256 864 886 limbs '+regions,
    'Limb edge '+f+' leg 4 section 0 triangle 277 length 14 radius 88',
    'Limb sweep '+f+' faces '+n+' hulls 4 skipped 0 candidates 5 samples 33 crossings 0',
    'Skin sweep '+f+' previous '+(f-1)+' triangles '+n)
}
const quadruped=padTrace.join('\n')
test('the production sweep saw the same consecutive skin poses as the audit',()=>{
  assert.throws(()=>run(quadruped.replace(/Skin sweep 105 .+/,' ')),/Missing or incomplete skin sweep/)
  assert.throws(()=>run(trace.replace('Skin sweep 95 previous 94','Skin sweep 95 previous 92')),/Stale skin sweep/)
  assert.throws(()=>run(quadruped.replaceAll('triangles 46416','triangles 46000')),/Missing or incomplete skin sweep/)
})
test('one continuous quadruped skin covers all soles, arms, hind limbs and trunk',()=>{
  assert.match(run(quadruped),/288 limb sweeps/)
  assert.throws(()=>run(quadruped.replace(/Pad motion 105 .+/,' ')),/Missing quadruped motion/)
  assert.throws(()=>run(quadruped.replace('soles 1239','soles 0')),/Missing or duplicate pad region/)
  assert.throws(()=>run(quadruped.replace('trunk 22660','trunk 22659')),/Incomplete mantle classification/)
  assert.throws(()=>run(quadruped.replace('46 previous 46416','46 previous 49000')),/Stale mantle pose/)
  assert.throws(()=>run(quadruped.replace(/Pad motion 288 .+\nLimb edge 288 .+\nLimb sweep 288 .+/,' ')),/Visible limb without motion/)
})
test('a toe or trunk transit fails even without a single endpoint overlap',()=>{
  for(const leg of [6,4]){
    const hit=quadruped.replace('crossings 0','crossings 1\nLimb transit 1 leg '+leg+' section 0 triangle 7 phi_cm -0.75')
    assert.throws(()=>run(hit),/1 crossings Limb transit/)
  }
})
test('only a real form change can restart pad history',()=>{
  const reset=quadruped.replace(/Pad motion 3 .+\nLimb edge 3 .+\nLimb sweep 3 .+/,'Limb sweep 3 initial pose')
  assert.throws(()=>run(reset),/Unexpected quadruped pose reset/)
  const change=reset.replace(/Contact audit 1 [\s\S]*?(?=Contact audit 3 )/,
    [1,2].map(n=>'Contact audit '+n+' body 28210 limbs 1\nSkin sweep '+n+' previous '+(n-1)+' triangles 43000\nMantle motion '+n+' previous 43000 current 43000 limbs 14624 trunk 43000\nLimb edge '+n+' leg 5 section 0 triangle 12 length 12 radius 88\nLimb sweep '+n+' faces 57624 hulls 4 skipped 0 candidates 4 samples 3 crossings 0\n').join(''))
  assert.match(run(change),/287 limb sweeps/)
})
