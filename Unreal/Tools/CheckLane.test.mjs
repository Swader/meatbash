import { test, after } from 'node:test'
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { join } from 'node:path'
import { tmpdir } from 'node:os'
import fs from 'node:fs'

const dir=fs.mkdtempSync(join(tmpdir(),'lane-'))
const log=join(dir,'Masonry.log')
after(()=>{fs.unlinkSync(log);fs.rmdirSync(dir)})
function view(change={}) {
  const rows=[]
  for(let i=0;i<32;i++) {
    if(i===change.skip)continue
    const t=(i/24).toFixed(3)
    const x=i===14&&change.flip?500:-500
    const yaw=change.spin?i*10:i%2?179:-179
    rows.push('Exchange view '+t+' player V(0) foe V(X=-120) goal V(X='+x+') eye V(0) lane 1.00 facing 0',
      'Lens motion '+i+' time '+t+' pitch -15 yaw '+yaw+' boom 500')
  }
  fs.writeFileSync(log,rows.join('\n'))
  const r=spawnSync(process.execPath,[join(import.meta.dirname,'CheckLane.mjs'),log],{encoding:'utf8'})
  if (r.error) throw r.error
  return r.status
}
test('crossing the yaw wrap leaves a rear approach steady',()=>assert.equal(view(),0))
test('a lane reversal fails even before the camera catches up',()=>assert.equal(view({flip:true}),1))
test('a large pan fails even with a steady lane',()=>assert.equal(view({spin:true}),1))
test('a missing frame cannot stand in for a smooth camera',()=>assert.equal(view({skip:15}),1))
