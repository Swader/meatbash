// Use on the raw controller replay log, including a packaged run.
// From editor 630 each visible section also tests the interiors of
// triangles. The bounded search does not certify the motion between
// frames or the appearance of props that have no collision geometry.
import assert from 'node:assert/strict'
import fs from 'node:fs'

const roof=process.argv[2]==='--roof'
const paths=process.argv.slice(roof?3:2)
assert(paths.length,'Pass one or more complete Controls, Wings, Surge, Cover or Breach logs')
let failed=false
for(const path of paths){
  const log=fs.readFileSync(path,'utf8')
  const clock=log.match(/Replay clock (\d+) Hz step ([\d.]+)/)
  const hz=clock?Number(clock[1]):24
  if(clock)assert(hz>=24&&Math.abs(Number(clock[2])*hz-1)<.001,'Unexpected game step in '+path)
  const count=hz*(log.includes('-StreetDefence')?90:/-Street(Circuit|Gait|Duel)\b/.test(log)?60:log.includes('-StreetGiantGait')?20:log.includes('-StreetCrossing')?17:/-Street(Wings|Surge)\b/.test(log)?9:12)
  const samples=new Set()
  for(const [,f,n] of log.matchAll(/Contact audit (\d+) body (\d+)/g)){
    if(+f>0&&+f<=count&&+n>0)samples.add(+f)
  }
  assert.equal(samples.size,count,'Incomplete final skin coverage in '+path)
  if(roof){
    const controls=Array.from(log.matchAll(/Controls (\d+) [^\r\n]*? pos (\S+) (\S+) (\S+) feet (\d+)/g),
      m=>m.slice(1).map(Number)).filter(r=>r[0]>=1&&r[0]<=count)
    assert.equal(controls.length,count,'Incomplete control trace in '+path)
    const [frame,,,z,feet]=controls.at(-1)
    assert.equal(frame,count,'Missing end of approach in '+path)
    const landed=z>1400&&feet>=2
    console.log(path,hz,'Hz final altitude',z,'cm, planted feet',feet)
    if(!landed)console.error('Did not finish standing on roof in '+path)
    failed ||= !landed
  }
  // Limbs can pass all joint and final-pose tests and still travel
  // through a rung between poses. The optional continuous audit
  // measures the rendered faces against fixed and moving hulls.
  if(log.includes('-StreetLimbSweep')){
    const frames=new Map(),initial=new Set(),hits=new Map(),faces=new Map()
    let skipped=0,steps=0
    for(const [,f] of log.matchAll(/Limb sweep (-?\d+) initial pose/g))initial.add(+f)
    for(const [,f,n,skip,tests,h] of log.matchAll(/Limb sweep (-?\d+) faces (\d+) hulls \d+ skipped (\d+) candidates \d+ samples (\d+) crossings (\d+)/g)){
      assert(+n>0&&!frames.has(+f)&&!initial.has(+f),'Invalid limb sample at '+f)
      frames.set(+f,+h)
      faces.set(+f,+n)
      skipped+=+skip
      steps+=+tests
    }
    for(const [,f] of log.matchAll(/Limb transit (-?\d+) leg /g))hits.set(+f,(hits.get(+f)??0)+1)
    assert.equal(initial.size+frames.size,log.match(/Limb sweep /g)?.length??0,'Unparsed limb motion in '+path)
    assert(initial.size&&frames.size,'Missing limb sweep in '+path)
    for(const [f,h] of frames){
      assert(initial.has(f-1)||frames.has(f-1),'Missing limb motion before '+f)
      assert.equal(h,hits.get(f)??0,'Incomplete limb crossing evidence at '+f)
    }
    for(const f of hits.keys())assert(frames.has(f),'Unclassified limb crossing at '+f)
    const torsos=new Map()
    for(const m of log.matchAll(/Mantle motion (-?\d+) previous (\d+) current (\d+) limbs (\d+) trunk (\d+)/g)){
      const [f,previous,current,limbs,trunk]=m.slice(1).map(Number)
      assert(!torsos.has(f)&&limbs>0&&trunk>0,'Missing or duplicate torso region at '+f)
      assert.equal(trunk,Math.min(previous,current),'Missing common torso faces at '+f)
      assert.equal(limbs+trunk,faces.get(f),'Incomplete body and limb coverage at '+f)
      torsos.set(f,{previous,current})
    }
    assert.equal(torsos.size,log.match(/Mantle motion /g)?.length??0,'Unparsed torso motion in '+path)
    const pads=new Map(),poses=new Map()
    for(const m of log.matchAll(/Pad motion (-?\d+) previous (\d+) current (\d+) soles (\d+) (\d+) (\d+) (\d+) limbs (\d+) (\d+) (\d+) (\d+) trunk (\d+)/g)){
      const [f,previous,current,...regions]=m.slice(1).map(Number)
      assert(!pads.has(f)&&regions.every(n=>n>0),'Missing or duplicate pad region at '+f)
      assert.equal(regions.reduce((a,b)=>a+b),faces.get(f),'Incomplete mantle classification at '+f)
      assert.equal(faces.get(f),Math.min(previous,current),'Missing common mantle faces at '+f)
      pads.set(f,{previous,current})
    }
    assert.equal(pads.size,log.match(/Pad motion /g)?.length??0,'Unparsed pad motion in '+path)
    for(const [,f,n,limbs] of log.matchAll(/Contact audit (\d+) body (\d+) limbs ([01])/g))
      if(+f>0&&+f<=count)poses.set(+f,{body:+n,separate:+limbs===1})
    assert.equal(poses.size,count,'Incomplete form coverage in '+path)
    for(let f=1;f<=count;f++){
      const now=poses.get(f),last=poses.get(f-1)
      assert(initial.has(f)||frames.has(f),'Visible limb without motion sample at '+f)
      if(now.separate){
        assert(!pads.has(f),'Unexpected pad sample for separate limbs at '+f)
        if(initial.has(f)){
          assert(!last||!last.separate||last.body!==now.body,'Unexpected torso pose reset at '+f)
          continue
        }
        assert(torsos.has(f),'Missing torso motion at '+f)
        if(torsos.has(f-1))assert.equal(torsos.get(f).previous,torsos.get(f-1).current,'Stale torso pose at '+f)
        continue
      }
      assert(!torsos.has(f),'Unexpected separate torso on quadruped at '+f)
      if(initial.has(f)){
        assert(last&&(last.separate||last.body!==now.body),'Unexpected quadruped pose reset at '+f)
        continue
      }
      assert(pads.has(f),'Missing quadruped motion at '+f)
      if(pads.has(f-1))assert.equal(pads.get(f).previous,pads.get(f-1).current,'Stale mantle pose at '+f)
    }
    assert(frames.has(count),'Missing final limb sweep')
    const moving=log.match(/Limb receiver -?\d+ moving /g)??[]
    const stale=log.match(/Limb receiver -?\d+ skipped [^\r\n]+/g)??[]
    // A clear final mesh alone does not establish that the contact
    // solver had a prior pose. Match its actual input to the separately
    // measured motion of the published triangles, including cap changes.
    const strokes=new Map()
    for(const [,f,prev,n] of log.matchAll(/Skin sweep (-?\d+) previous (-?\d+) triangles (\d+)/g)){
      // Flight can start with visible legs during the camera warmup.
      // Check those strokes against their signed frame numbers too.
      if((+f<1||+f>count)&&!frames.has(+f))continue
      assert.equal(+prev,+f-1,'Stale skin sweep at '+f)
      assert(!strokes.has(+f),'Duplicate skin sweep at '+f)
      strokes.set(+f,+n)
    }
    for(const [f,state] of [...torsos,...pads]){
      assert.equal(strokes.get(f),Math.min(state.previous,state.current),'Missing or incomplete skin sweep at '+f)
    }
    const unknown=log.match(/Limb receiver -?\d+ missing [^\r\n]+/g)??[]
    assert.equal(unknown.length,0,'Missing receiver history or hull '+unknown[0])
    if(stale.length||moving.length){
      assert.equal(stale.length,skipped,'Incomplete coverage of skipped receivers')
      const missed=stale.filter(row=>!row.endsWith('reason new or reshaped'))
      assert.equal(missed.length,0,'Receiver outside the motion registry '+missed[0])
    }
    const edges=new Set()
    let longest=0,frame=0
    for(const [,f,length,r] of log.matchAll(/Limb edge (-?\d+) leg -?\d+ section -?\d+ triangle -?\d+ length (\S+) radius (\S+)/g)){
      assert(frames.has(+f)&&!edges.has(+f)&&+r>0&&+length>=0,'Invalid limb edge sample '+f)
      edges.add(+f)
      if(length/r>longest){longest=length/r;frame=+f}
    }
    if(log.includes('Limb edge ')||pads.size){
      assert.equal(edges.size,frames.size,'Incomplete edge sample coverage')
      console.log(path,'largest skin edge',longest.toFixed(3),'body radii at frame',frame)
      assert(longest<=1,'A triangle stretched farther than a body radius at '+frame)
    }
    console.log(path,frames.size,'limb sweeps,',steps,'triangle samples,',skipped,'moving or unavailable receivers skipped,',moving.length,'moving overlaps checked')
  }
  const crossings=log.match(/(?:Web transit|Wheel crossing|Limb transit) [^\r\n]+/g)??[]
  if(crossings.length){
    console.error(path,crossings.length,'crossings',crossings[0])
    failed=true
  }
  if(log.includes('-StreetWings')){
    const swept=new Set()
    for(const [,f,n] of log.matchAll(/Web sweep (\d+) faces (\d+) candidates \d+ samples \d+/g)){
      assert(+n>0&&!swept.has(+f),'Invalid swept wing sample '+f)
      swept.add(+f)
    }
    assert(swept.size>0,'Missing final wing motion samples')
    for(let f=Math.min(...swept);f<=Math.max(...swept);f++)
      assert(swept.has(f),'Missing wing motion between poses at '+f)
    const frames=new Map()
    for(const [,f,k,body,foot,plant] of log.matchAll(/Flight sole (\d+) leg (\d+) root V\([^\n]*?Z=([^,)]*)\) ankle V\([^\n]*?Z=([^,)]*)\)[^\n]*? plant (\S+) point/g)){
      const sample=frames.get(+f)??{z:+body,legs:new Map(),plants:0}
      sample.legs.set(+k,+body-foot)
      if(plant!=='None')sample.plants++
      frames.set(+f,sample)
    }
    const lastDrop=Array.from(frames).findLast(([f,p])=>p.plants>=3&&frames.get(f-1)?.plants<3&&
      frames.get(f-4)?.z-p.z>100)
    assert(lastDrop,'Missing fast landing on the rooftop')
    const [f]=lastDrop
    let stretch=0
    for(let i=f-6;i<=f;i++){
      const now=frames.get(i),last=frames.get(i-1)
      assert(now?.legs.size===6&&last?.legs.size===6,'Missing ankle samples before landing')
      for(const [leg,len] of now.legs)stretch=Math.max(stretch,len-last.legs.get(leg))
    }
    console.log('Touchdown',f,'largest one-frame leg extension',stretch.toFixed(2),'cm')
    assert(stretch<60,'A foot crossed more than 60 cm relative to the body while unfolding')
  }
  const hits=new Map()
  let measured=0
  for(const [,f,part,d,n,point,obj,component,slot] of log.matchAll(
      /Skin intrusion (\d+) (\w+) depth (\S+) count (\d+) point (\d+) at .+? object (\S+) (\S+) slot (-?\d+)/g)){
    measured++
    if(+f<1||+f>count)continue
    assert(Number.isFinite(+d)&&+d>0&&+n>0,'Invalid penetration measurement')
    const key=[part,obj,component,slot].join(' ')
    const hit=hits.get(key)??{frames:new Set(),worst:0}
    hit.frames.add(+f)
    if(+d>hit.worst)Object.assign(hit,{worst:+d,frame:+f,point:+point,samples:+n})
    hits.set(key,hit)
  }
  assert.equal(measured,log.match(/Skin intrusion /g)?.length??0,'Unparsed intrusion in '+path)
  console.log(path,samples.size,'poses,',hits.size,'surface pairs over 2.5 mm')
  for(const [pair,h] of [...hits].sort((a,b)=>b[1].worst-a[1].worst))
    console.error(pair,h.frames.size,'frames, worst',h.worst,'cm at frame',h.frame,'vertex',h.point,'affected samples',h.samples)
  failed ||= hits.size>0
}
if(failed)process.exitCode=1

