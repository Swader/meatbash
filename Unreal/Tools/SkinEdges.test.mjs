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

test('Repeated pressure on the same leg survives an unchanged final sweep',()=>{
  const read=(change={})=>{
    const rows=[],legs=[]
    for(let n=1;n<=12;++n) {
      const {link='9-9',bone=9,cm=47,skip=false,foot=2}=change[n]??{}
      const t=+(n/30).toFixed(2)
      if(n%4===0) {
        if(!skip)rows.push(`Loaded skin ${t} actual ${cm} cm tension 0.6 link ${link}`)
        legs.push({t,leg:foot,ratio:n===8 ? .124 : .31,loaded:n===4?1:0})
      }
      rows.push(`Final edge ${n} initial 54 proposed 54 delivered 54 a 2 b 3 bone ${bone} finish other`)
      rows.push(`Fibre growth ${n} cm 0 a 0 b 0`)
    }
    return skinEdges(rows.join('\n'),legs)
  }
  const report=read()
  assert.doesNotThrow(()=>checkSkinEdges('street',report,12))
  assert.deepEqual(report.legRuns,[{leg:2,start:4,end:12,samples:3,unsupported:2,peakExcessCm:47,minWidthRatio:.124,minFinalCm:54}])
  for(const middle of [{skip:true},{cm:15},{bone:6},{link:'9-6'},{foot:0},{bone:3,link:'3-3',foot:0}])
    assert.deepEqual(read({8:middle}).legRuns,[])
})

test('A natural long seam cannot hide a deformed short fibre or a missing measurement',()=>{
  const check=sample=>checkSkinEdges('street',capture(768,{601:sample}),768)
  assert.throws(()=>check({growth:50}),/fibre.*601/)
  assert.throws(()=>check({skip:true}),/invalid fibre/)
  assert.doesNotThrow(()=>check({growth:49.99}))
})
