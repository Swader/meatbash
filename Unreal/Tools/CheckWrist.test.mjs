import {after,test} from 'node:test'
import assert from 'node:assert/strict'
import {spawnSync} from 'node:child_process'
import {join} from 'node:path'
import {tmpdir} from 'node:os'
import fs from 'node:fs'

const dir=fs.mkdtempSync(join(tmpdir(),'wrist-'))
const log=join(dir,'Masonry.log')
after(()=>{fs.unlinkSync(log);fs.rmdirSync(dir)})
const shape=(who,width,time='1.375')=>
  'Stroke shape '+time+' '+who+' contact 1 pressure 0.54 length 143.5 elbow 42.1 upper 47.7 joint 46.5 lower 47.6 wrist '+width
const hit='Strike arc 1.375 loaded 1 shoulder V(X=0) wrist V(X=1) contact V(X=51) arm 0.238 pressure 0.537'
function check(...lines) {
  fs.writeFileSync(log,lines.map(line=>'[ 81]LogTemp: Display: '+line).join('\r\n'))
  const run=spawnSync(process.execPath,[join(import.meta.dirname,'CheckWrist.mjs'),log],{encoding:'utf8'})
  if(run.error) throw run.error
  return run.status
}
test('later narrow rival wrist cannot invalidate the hit',()=>
  assert.equal(check(shape('brute',36),hit,shape('ochre',12)),0))
test('later broad rival wrist cannot hide a gap',()=>
  assert.equal(check(shape('brute',12),hit,shape('ochre',36)),1))
test('a different time cannot supply the wrist width',()=>
  assert.equal(check(shape('brute',36,'1.374'),hit),1))
test('one wrist sample cannot cover two contacts',()=>
  assert.equal(check(shape('brute',36),hit,hit),1))
