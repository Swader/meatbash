import {test,after} from 'node:test'
import assert from 'node:assert/strict'
import {spawnSync} from 'node:child_process'
import {join} from 'node:path'
import {tmpdir} from 'node:os'
import fs from 'node:fs'

const dir=fs.mkdtempSync(join(tmpdir(),'display-'))
const log=join(dir,'Breach.log')
after(()=>{fs.unlinkSync(log);fs.rmdirSync(dir)})
function cabinet({gap=false,rim='1111',centre=1,impact=1,receiver=52,point='3.1200',delay=0,rebound='1111',lens=''}={}) {
  const view=(f,held,visible,edges)=>
    'Display view '+f+' at '+(f/24).toFixed(3)+' held '+held+' centre '+visible+' rim '+edges+
    ' margins 0.2010 0.1870 0.0911 0.0801'
  fs.writeFileSync(log,[view(40,1,1,'1111'),gap?'':view(41,0,centre,rim),view(42,0,1,'1111'),
    'Display touch '+(42+delay)+' receiver '+receiver+' point 2.4231 0.0000 '+point+' clear '+impact,
    'Projectile struck floor','Throw spent 43 receiver 52 point 2.4231 0.0000 3.1200',
    view(43,0,1,rebound),lens].join('\n'))
  const check=spawnSync(process.execPath,[join(import.meta.dirname,'CheckDisplay.mjs'),log],{encoding:'utf8'})
  if (check.error) throw check.error
  return check.status
}
test('hidden rebound after clear impact',()=>assert.equal(cabinet({rebound:'0000'}),0))
test('adjacent frame has the same contact',()=>assert.equal(cabinet({delay:1}),1))
test('different collider',()=>assert.equal(cabinet({receiver:51}),1))
test('different location',()=>assert.equal(cabinet({point:'3.1000'}),1))
test('visible cabinet, rim and impact',()=>assert.equal(cabinet(),0))
test('visible centre with an occluded top',()=>assert.equal(cabinet({rim:'1101'}),1))
test('covered centre with a clear outline',()=>assert.equal(cabinet({centre:0}),1))
test('impact behind another object',()=>assert.equal(cabinet({impact:0}),1))
test('missing contact record',()=>assert.equal(cabinet({impact:-1}),1))
test('lost frame during flight',()=>assert.equal(cabinet({gap:true}),1))
test('lens pose missing during flight',()=>assert.equal(cabinet({lens:'Lens motion 40 time 1.66 pitch 9 yaw 179 boom 280'}),1))
test('a camera cut hides a throw even with a clear outline',()=>{
  const move=(frame,boom,yaw=0)=>'Lens motion '+frame+' time '+frame/24+' pitch 8 yaw '+yaw+' boom '+boom
  const flight=(boom,yaw=0)=>[move(40,572),move(41,532),move(42,boom,yaw)].join('\n')
  assert.equal(cabinet({lens:flight(217)}),1)
  assert.equal(cabinet({lens:flight(660)}),1)
  assert.equal(cabinet({lens:flight(532,17)}),1)
  assert.equal(cabinet({lens:flight(532,15)}),0)
})
test('a cut while lifting the cabinet can leave the flight smooth',()=>{
  const move=(frame,boom)=>'Lens motion '+frame+' time '+frame/24+' pitch 8 yaw 25 boom '+boom
  const lift=(from)=>[move(39,from),move(40,310),move(41,321),move(42,333)].join('\n')
  assert.equal(cabinet({lens:lift(552)}),1)
  assert.equal(cabinet({lens:lift(320)}),0)
})
test('a lateral camera cut has no effect on boom length',()=>{
  const lift=[39,40,41,42].map(f=>'Lens motion '+f+' time '+f/24+' pitch 8 yaw 25 boom 325').join('\n')
  const cut=t=>'Camera transition at '+t+' moved 302 cm, 0.0 degrees, from V(X=0) to V(X=302)'
  assert.equal(cabinet({lens:lift+'\n'+cut('1.67')}),1)
  assert.equal(cabinet({lens:lift+'\n'+cut('1.79')}),0)
})
test('a cut on the second rebound step can follow a steady throw',()=>{
  const move=(frame,boom)=>'Lens motion '+frame+' time '+frame/24+' pitch 8 yaw 25 boom '+boom
  const recover=(end)=>[move(40,196),move(41,164),move(42,135),move(43,118),move(44,end)].join('\n')
  assert.equal(cabinet({lens:recover(527)}),1)
  assert.equal(cabinet({lens:recover(151)}),0)
})
test('yaw wraps and the rebound stays out of the flight measurement',()=>{
  const lens=[179,-179,-178,-102].map((y,i)=>
    'Lens motion '+(i+40)+' time '+((i+40)/24)+' pitch 9 yaw '+y+' boom '+(i===0?300:260)).join('\n')
  assert.equal(cabinet({lens}),0)
  const result=spawnSync(process.execPath,[join(import.meta.dirname,'CheckDisplay.mjs'),log],{encoding:'utf8'})
  assert.match(result.stdout,/yaw 2\.00 deg, retraction 40\.00 cm/)
})
