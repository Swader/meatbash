import {test} from 'node:test'
import assert from 'node:assert/strict'
import {checkSkinEdges,skinEdges} from './SkinEdges.mjs'

// Contact can tear a short fibre even when it never becomes the
// longest edge. Preserve both measurements through the entire replay.
function capture(count, change={}) {
  const rows=[]
  for(let n=1;n<=count;n++) {
    const {free=82,span=82,growth=0,skip=false}=change[n]??{}
    rows.push(`Final edge ${n} initial 82 proposed ${free} delivered ${span} a 1 b 2 bone 3 finish iron`)
    if(!skip) rows.push(`Fibre growth ${n} cm ${growth} a 3 b 4`)
  }
  return skinEdges(rows.join('\n'))
}

test('The collapse contact check includes the late escape',()=>{
  assert.doesNotThrow(()=>checkSkinEdges('street',capture(768),768))
  assert.throws(()=>checkSkinEdges('street',capture(670),768),/one skin edge sample/)
  const failed=capture(768,{579:{free:2.67,span:576.24}})
  assert.throws(()=>checkSkinEdges('street',failed,768),/skin.*579/)
})

test('A natural long seam cannot hide a deformed short fibre or a missing measurement',()=>{
  const check=sample=>checkSkinEdges('street',capture(768,{601:sample}),768)
  assert.throws(()=>check({growth:50}),/fibre.*601/)
  assert.throws(()=>check({skip:true}),/invalid fibre/)
  assert.doesNotThrow(()=>check({growth:49.99}))
})
