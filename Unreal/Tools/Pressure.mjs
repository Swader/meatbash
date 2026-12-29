// Run with one or more Collapse.log or PackageCollapse.log files.
import fs from 'node:fs'
import path from 'node:path'
import {quantile,skinEdges,checkSkinEdges} from './SkinEdges.mjs'

const check=process.argv[2]==='--check'
const files=process.argv.slice(check?3:2)
if(!files.length) throw Error('Provide at least one collapse log')
for(const file of files) {
  const log=fs.readFileSync(file,'utf8')
  const rows=new Map()
  const byTime=t=>{
    if(!rows.has(t))rows.set(t,{time:Number(t)})
    return rows.get(t)
  }
  for(const [,t,fill,pin,squeeze] of log.matchAll(/Displaced ([.\d]+) bulk ([-.\d]+) trapped (\d) squeeze ([.\d]+)/g))
    Object.assign(byTime(t),{fill:+fill,pin:+pin,squeeze:+squeeze})
  for(const [,t,space] of log.matchAll(/Pile room ([.\d]+) ratio ([.\d]+)/g))
    byTime(t).capacity=+space
  for(const [,t,gap] of log.matchAll(/Tread ([.\d]+).*? gap ([.\d -]+)/g))
    byTime(t).gaps=gap.trim().split(' ').map(Number).filter(x=>x>=0)
  const crawl=[...rows.values()].filter(r=>r.squeeze>=.5)
  if(!crawl.length)throw Error('No crawl samples in '+file)
  const failures=crawl.filter(r=>r.fill<.4)
  const sight=Array.from(log.matchAll(/Skin coverage ([.\d]+) visible (\d+) obscured (\d+) clipped (\d+) total (\d+)/g),m=>m.slice(1).map(Number))
  // A floor-limited cut stops before the face of the nearest limb.
  // Compare the actual visible skin after camera motion with the
  // requested cut in the same frame. Ignore gaps across camera cuts.
  const floorCuts=new Map(Array.from(log.matchAll(/Buried view ([.\d]+) blocked \d+ clip ([.\d]+) of ([.\d]+)/g),
    ([,time,cut,requested])=>[Number(time),Number(requested)-Number(cut)]))
  let hiddenRun=0,lastHidden=-Infinity,limited=0,longest=null
  for(const [t,seen,,,total] of sight) {
    if(total<=2*seen){hiddenRun=0;continue}
    if(floorCuts.get(t)>.1) limited++
    hiddenRun=t-lastHidden>.06?1:hiddenRun+1
    lastHidden=t
    if(!longest||hiddenRun>longest.frames)longest={end:t,frames:hiddenRun}
  }
  const visible=sight.reduce((sum,r)=>sum+r[1],0),all=sight.reduce((sum,r)=>sum+r[4],0)
  const deep=Array.from(log.matchAll(/Spall bounds ([.\d]+) id \d+ vertices \d+ depth ([.\d]+) thickness ([.\d]+)(?:[^\r\n]*? material (\d+))?/g),m=>m.slice(1).map(Number)).filter(r=>r[1]>.19*r[2])
  const materials={}
  for(const [,,,kind] of deep){
    const material=!Number.isFinite(kind)?'unclassified':kind<4?'concrete':kind<6?'brick':'glass'
    materials[material]=(materials[material]??0)+1
  }
  const face=Array.from(log.matchAll(/Strike visibility ([.\d]+) load ([.\d]+) face ([.\d]+)/g),m=>m.slice(1).map(Number)).filter(r=>r[1]>=.75)
  const gaps=crawl.flatMap(r=>r.gaps||[])
  const stretch=Array.from(log.matchAll(/Tissue stretch ([.\d]+) before ([.\d]+) after ([.\d]+)/g),m=>m.slice(1).map(Number))
  const totalBefore=stretch.reduce((sum,r)=>sum+r[1],0)
  const totalAfter=stretch.reduce((sum,r)=>sum+r[2],0)
  const peaks=Array.from(log.matchAll(/Tissue stretch ([.\d]+).*?peak cm ([.\d]+) to ([.\d]+)/g),m=>m.slice(1).map(Number))
  const growth=peaks.filter(r=>r[2]>r[1]+.01).sort((a,b)=>(b[2]-b[1])-(a[2]-a[1]))
  const loaded=Array.from(log.matchAll(/Loaded skin ([.\d]+) actual ([.\d]+) cm/g),m=>m.slice(1).map(Number))
  const feet=Array.from(log.matchAll(/Loaded feet ([.\d]+) visible (\d+) bearing (\d+)/g),m=>m.slice(1).map(Number))
  const bearing=feet.filter(r=>r[2]>0)
  // Match a loaded palm in its support frame, including a moving slab.
  // Score approach to the palm from the initial body position, independent
  // of later turns of the camera or the creature.
  const paw=[null,null], holds=[]
  const xyz=s=>['X','Y','Z'].map(k=>Number(s.match(new RegExp(k+'=([-0-9.]+)'))?.[1]||0))
  const dist=(a,b)=>Math.hypot(...a.map((v,k)=>v-b[k]))
  for(const [,t,i,base,point,offset,front,force] of log.matchAll(/Forepaw ([.\d]+) side ([01]) base ([\d.-]+) point V\((.*?)\) core V\((.*?)\) ahead ([-.\d]+) load ([.\d]+)/g)) {
    const p=xyz(point),core=xyz(offset)
    const last=paw[i]
    if(+force<=0){paw[i]=null;continue}
    if(!last||last.base!==base||+t-last.end>.18||dist(p,last.p)>3){
      paw[i]={at:+t,end:+t,p,core,base,ahead:+front}
      continue
    }
    last.end=+t
    if(last.ahead<=0)continue
    holds.push({start:last.at,end:+t,leg:+i,approach:+(Math.hypot(...last.core)-Math.hypot(...core)).toFixed(2)})
  }
  const braces=[...log.matchAll(/Brace sight ([.\d]+) bearing (\d+) palms (\d+) entire (\d+)/g)]
  const lift=[...log.matchAll(/Standing push ([.\d]+) radius ([.\d]+) contact ([.\d]+) drive ([.\d]+) speed ([-.\d]+)/g)]
  const fore=[...log.matchAll(/Loaded palms ([.\d]+) visible (\d+) bearing (\d+)/g)].filter(x=>+x[3]>0)
  const patches=[...log.matchAll(/Sole patch ([.\d]+) leg (\d) correction ([.\d]+) gap ([.\d]+)/g)]
  const tube=[...log.matchAll(/Bar test ([.\d]+) segments (\d+) crossings (\d+) surface (\d+)/g)]
  const bars=[...log.matchAll(/Bar test ([.\d]+) segments (\d+) crossings (\d+)/g)]
  const reach=new Map([...log.matchAll(/Leg reach ([.\d]+) foot (\d) offset ([.\d]+) held (\d)/g)].map(([,t,k,d])=>[t+'/'+k,+d]))
  const legs=[...log.matchAll(/Leg section ([.\d]+) foot (\d) width ([.\d]+) ratio ([.\d]+) loaded (\d)/g)]
    .map(([,t,k,width,ratio,loaded])=>({t:+t,leg:+k,width:+width,ratio:+ratio,loaded:+loaded,offset:reach.get(t+'/'+k)}))
  const support=legs.filter(l=>l.loaded&&l.t>=10)
  const beforeAfter=[...log.matchAll(/Calf load ([.\d]+) foot (\d) width ([.\d]+) to ([.\d]+)/g)]
    .map(([,t,k,before,after])=>({t:+t,leg:+k,before:+before,after:+after})).filter(s=>s.t>=10)
  const forearms=new Map([...log.matchAll(/Arm visibility ([.\d]+) load ([.\d]+) samples (\d+) visible (\d+)/g)]
    .map(([,t,,n,k])=>[t,+k/+n]))
  const joint=face.filter(([t])=>forearms.has(t.toFixed(2)))
  // These are projected margins, not proof of an unobstructed view.
  // Match each hit to the nearest camera sample in simulation time.
  const duels=[...log.matchAll(/Rival framing ([.\d]+) weight ([.\d]+) in frame ([.\d]+) separation ([.\d]+) margin ([-.\d]+)/g)]
    .map(m=>m.slice(1).map(Number))
  const duelHits=[...log.matchAll(/Wound ([.\d]+) push [^\n]+? solved 0 load ([.\d]+)/g)].map(([,at,load])=>{
    const near=duels.filter(([t])=>Math.abs(t-at)<.093)
      .sort(([a],[b])=>Math.abs(a-at)-Math.abs(b-at))[0]
    return {at:+at,load:+load,margin:near?.[4]??null,separation:near?.[3]??null}
  })
  const preserved=[...log.matchAll(/Rival in front of cut ([.\d]+) by ([.\d]+) cm eye clearance ([-.\d]+)/g)]
    .map(m=>m.slice(1).map(Number))
  // This is integrated extinction in the moving ellipsoids. It
  // estimates the column ahead of the lens without sampling pixels.
  const columns=Array.from(log.matchAll(/Dust sight ([.\d]+) through ([.\d]+) desired ([.\d]+) alternate ([.\d]+) active ([.\d]+) mass ([.\d]+)/g),m=>{
    const [time,depth,goal,eye,amount,kg]=m.slice(1).map(Number)
    return {time,depth,goal,eye,amount,kg}
  })
  const turns=columns.filter(s=>s.amount>0)
  const lost=columns.filter((s,i)=>i>0&&s.kg<columns[i-1].kg-.5&&s.time-columns[i-1].time<.12)
  const core=[...log.matchAll(/Core view (\d+) rays (\d+) empty (\d+) cut (\d+) behind (\d+)/g)]
    .map(([,frame,total,empty,cut,behind])=>({frame:+frame,total:+total,empty:+empty,cut:+cut,behind:+behind}))
  const middle=core.filter(s=>s.total>0)
  const coreView=core.length?{samples:core.length,outside:core.length-middle.length,
    missing:middle.filter(s=>s.empty>0).length,
    clipped:middle.filter(s=>s.cut>0).length,
    covered:middle.filter(s=>s.behind*2>s.total).length,
    worstGap:middle.toSorted((a,b)=>b.empty/b.total-a.empty/a.total)[0],
    worstBlock:middle.toSorted((a,b)=>b.behind/b.total-a.behind/a.total)[0]}:null
  const summary={
    coreView,
    dust:columns.length?{samples:columns.length,steered:turns.length,
      depth95:quantile(columns.map(s=>s.depth),.95),goal95:quantile(columns.map(s=>s.goal),.95),
      worst:columns.toSorted((a,b)=>b.depth-a.depth)[0],injuries:lost.length,
      obscured:lost.filter(s=>s.depth>1.).map(s=>[s.time,s.kg,s.depth])}:null,
    rival:duels.length?{samples:duels.length,hits:duelHits,protected:preserved.length,
      minClearance:quantile(preserved.map(m=>m[2]),0),intersections:preserved.filter(m=>m[2]<2.).length}:null,
    jointViews:joint.length||null,
    visibleHand:joint.length?joint.filter(([t])=>forearms.get(t.toFixed(2))>=.5).length:null,
    visibleContact:joint.length?joint.filter(([t,,v])=>v>0&&forearms.get(t.toFixed(2))>=.5).length:null,
    sleeve:beforeAfter.length?{samples:beforeAfter.length,
      width05Cm:['before','after'].map(key=>quantile(beforeAfter.map(s=>s[key]),.05)),
      width50Cm:['before','after'].map(key=>quantile(beforeAfter.map(s=>s[key]),.5)),
      narrowed:beforeAfter.filter(s=>s.after<s.before-1).length,
      widened:beforeAfter.filter(s=>s.after>s.before+1).length}:null,
    calf:support.length?{samples:support.length,widthRatio05:quantile(support.map(s=>s.ratio),.05),
      belowHalf:support.filter(l=>l.ratio<.5).length,offset95Cm:quantile(support.map(s=>s.offset),.95),
      over5cm:support.filter(l=>l.offset>5).length,lowWidth:support.toSorted((a,b)=>a.ratio-b.ratio)[0],
      worstOffset:support.toSorted((a,b)=>b.offset-a.offset)[0]}:null,
    barSamples:bars.length||null,
    barTests:bars.length?bars.reduce((s,x)=>s+Number(x[2]),0):null,
    barHits:bars.length?bars.reduce((s,x)=>s+Number(x[3]),0):null,
    steelFaceHits:tube.length?tube.reduce((s,x)=>s+Number(x[4]),0):null,
    steelFaceFrames:tube.length?tube.filter(x=>+x[4]).length:null,
    barFrames:bars.length?bars.filter(x=>+x[3]).length:null,
    braceViews:braces.length||null,
    visibleWholeLeg:braces.length?braces.filter(row=>+row[4]>0).length:null,
    standingSamples:lift.length||null,
    pushingWithoutTread:lift.length?lift.filter(r=>+r[3]===0&&+r[4]>0).length:null,
    bearingPalmViews:fore.length||null,
    visiblePalm:fore.length?fore.filter(x=>+x[2]>0).length:null,
    patches:patches.length||null,
    correction95Cm:quantile(patches.map(x=>+x[3]),.95),
    maxPatchGapCm:quantile(patches.map(x=>+x[4]),1),
    stablePawSamples:log.includes('Forepaw ')?holds.length:null,
    bestPawApproach:holds.sort((a,b)=>b.approach-a.approach)[0]??null,
    bearingViews:feet.length?bearing.length:null,
    visibleBearing:feet.length?bearing.filter(r=>r[1]>0).length:null,
    actualExcessP95Cm:quantile(loaded.map(r=>r[1]),.95),
    over15cm:loaded.filter(r=>r[1]>15).length,
    loadedSamples:loaded.length,
    actualPeak:loaded.reduce((p,r)=>!p||r[1]>p[1]?r:p,null),
    largestExcessCm:peaks.reduce((max,r)=>[Math.max(max?.[0]??0,r[1]),Math.max(max?.[1]??0,r[2])],null),
    peakIncreased:peaks.length?growth.length:null,worstGrowth:growth[0]??null,
    stretchSamples:stretch.length,stretchIncreased:stretch.filter(r=>r[2]>r[1]+1e-5).length,
    excessStretchReductionPercent:totalBefore?+(100*(1-totalAfter/totalBefore)).toFixed(2):null,
    capture:path.basename(path.dirname(file)),sampleCount:crawl.length,
    fillMedian:quantile(crawl.map(r=>r.fill),.5),minimum:crawl.reduce((a,b)=>a.fill<b.fill?a:b),
    fillBelow40:failures.length,roomAtLowFill:quantile(failures.map(r=>r.capacity),.5),
    contacts:gaps.length,soleAbove5cm:gaps.filter(x=>x>5).length,
    plantedCounts:[0,1,2,3,4].map(n=>crawl.filter(r=>r.gaps?.length===n).length),
    loadedWithoutFeet:face.filter(([t])=>rows.get(t.toFixed(2))?.gaps?.length===0).length,
    visiblePercent:all?+(100*visible/all).toFixed(2):null,
    burial:sight.length?{frames:sight.length,belowHalfWithFloorLimit:limited,longestBelowHalf:longest}:null,
    clippedSamples:sight.reduce((sum,r)=>sum+r[3],0),
    clippedFrames:sight.filter(r=>r[3]>0).length,
    lessThanHalf:sight.filter(r=>r[4]>2*r[1]).length,
    deepEntries:deep.length,deepFrames:new Set(deep.map(r=>r[0])).size,materials,
    loadedViews:face.length,hiddenFace:face.filter(r=>r[2]===0).length,
    uprightStrideCm:Number(log.match(/Free stride ([.\d]+) cm/)?.[1])||null,
    escapedAt:log.match(/Market escape on foot at ([.\d]+)/)?.[1]??null,
    clearedAt:log.match(/Clear of overhead rubble at ([.\d]+)/)?.[1]??null
  }
  // Pair the camera pose with the buried frames only. Ignore the cut
  // from outside and the return to chase, including any intervening gap.
  const inside = new Set(Array.from(log.matchAll(/Buried view ([\d.]+) blocked/g),m=>Math.round(Number(m[1])*100)))
  const lens = Array.from(log.matchAll(/Lens motion (\d+) time ([\d.]+) pitch ([-\d.]+) yaw ([-\d.]+) boom ([\d.]+)/g),m=>m.slice(1).map(Number))
  let prior=null,swing=[],previousYaw=0,previousPitch=0,peak=null,reversals=0
  const degrees=[],pitch=[],steps=[],dolly=[]
  for(const sample of lens){
    const [frame,t,p,y]=sample
    const dt=t-(prior?.[1]??t)
    const key=Math.round(t*100)
    if(![key,key-1,key+1].some(k=>inside.has(k))){prior=null;continue}
    if(!prior||prior[0]+1!==frame||dt<=0){
      swing=[];previousYaw=previousPitch=0
    }else{
      const dy=((y-prior[3]+540)%360)-180,dp=p-prior[2]
      degrees.push(Math.abs(dy/dt));pitch.push(Math.abs(dp/dt))
      steps.push(Math.hypot(dy-previousYaw,dp-previousPitch)/dt)
      if(sample[4]>0&&prior[4]>0)dolly.push(100*Math.abs(sample[4]/prior[4]-1))
      if((dy*previousYaw<0&&Math.min(Math.abs(dy),Math.abs(previousYaw))>1.5)||
         (dp*previousPitch<0&&Math.min(Math.abs(dp),Math.abs(previousPitch))>1.5))reversals++
      previousYaw=dy;previousPitch=dp
      swing.push([t,dy])
      while(swing.length&&swing[0][0]<=t-1)swing.shift()
      const net=Math.abs(swing.reduce((sum,[,v])=>sum+v,0))
      if(!peak||net>peak.yaw)peak={end:t,yaw:+net.toFixed(2)}
    }
    prior=sample
  }
  const approach=[...log.matchAll(/Exterior sight (\d+) time ([.\d]+) near (\d+)/g)]
  if(approach.length){
    let last=-2,streak=0,allNear=0,maxRun=0
    for(const [,frame,,hits] of approach) {
      if(Number(hits)!==9)continue
      allNear++
      streak=Number(frame)===last+1?streak+1:1
      maxRun=Math.max(streak,maxRun)
      last=Number(frame)
    }
    summary.exterior={samples:approach.length,allNear,maxRun,lastTime:Number(approach.at(-1)[2])}
  }
  const force=Array.from(log.matchAll(/Pile push ([.\d]+) loss ([.\d]+) kN ([.\d]+) up ([-.\d]+)(?: delta ([.\d]+))?(?: ground ([.\d]+) free ([.\d]+))?/g),m=>m.slice(1).map(Number))
  const speeds=Array.from(log.matchAll(/Tread ([.\d]+) root [-.\d]+ speed ([-.\d]+) mask/g),m=>m.slice(1).map(Number))
  const overburden=force.filter(x=>x[1]>.10)
  const moving=new Map(speeds.map(([t,v])=>[t,v]))
  const recoil=overburden.map(([t])=>moving.get(t)).filter(Number.isFinite)
  summary.push={count:overburden.length,kN95:quantile(overburden.map(x=>x[2]),.95),
    delta95:quantile(overburden.map(x=>x[4]),.95),speed95:quantile(recoil,.95),speedMax:quantile(recoil,1)}
  const braced=overburden.filter(x=>x[5]>0)
  if(overburden.some(x=>Number.isFinite(x[5]))) {
    summary.push.braced=braced.length
    if(braced.length) {
      summary.push.blocked95=quantile(braced.map(x=>x[5]),.95)
      summary.push.free95=quantile(braced.map(x=>x[6]),.95)
    }
  }
  summary.orbit={steps:degrees.length,boomPct95:quantile(dolly,.95),boomPctMax:quantile(dolly,1),yaw95:quantile(degrees,.95),pitch95:quantile(pitch,.95),
    rateChange95:quantile(steps,.95),peakOneSecond:peak,reversals}
  // A probe to the centre can miss a girder across the shoulder.
  // Report the dominant object only on frames where the renderer's
  // skin samples and visibility queries refer to the same pose.
  const gate=new Map(sight.map(row=>[row[0],row]))
  const cover=new Map()
  for(const [,at,member,finish,n,count] of log.matchAll(/Screen load ([.\d]+) front (\S+) finish (\S+) covers (\d+) of (\d+)/g)){
    const row=gate.get(+at)
    if(!row||row[4]!==+count||+n>row[2]||+n<=.1*count) throw Error('Unmatched foreground samples at '+at)
    const item=cover.get(member)??{member,finish,poses:0,peak:0}
    item.poses++
    if(n/count>item.peak){item.peak=n/count;item.time=+at}
    cover.set(member,item)
  }
  if(cover.size) summary.foreground=[...cover.values()].sort((a,b)=>b.poses-a.poses||b.peak-a.peak)
    .slice(0,4).map(r=>({...r,peak:+r.peak.toFixed(3)}))
  const shoves=Array.from(log.matchAll(/Shove visibility ([.\d]+) load ([.\d]+) face ([.\d]+)/g),m=>m.slice(1).map(Number))
  if(shoves.length)summary.shoveView={samples:shoves.length,visible:shoves.filter(v=>v[2]>0).length,
    halfOrMore:shoves.filter(v=>v[2]>=.5).length}
  const openings=Array.from(log.matchAll(/Crawl sight (\d+) in ([01]) world ([01]) body (\S+) clear ([01]) ahead ([01]) turn ([01])/g))
  if(openings.length){
    // A bend can lead to standing room beyond the point being
    // observed. A clear first leg does not prove a direct exit.
    const tally={samples:openings.length,visible:0,offscreen:0,behindDebris:0,behindBody:0,
      headroom:0,visibleHeadroom:0,turns:0,directHeadroom:0,visibleDirectHeadroom:0}
    const seen=new Set()
    for(const [,frame,inside,block,skin,clear,ahead,turn] of openings){
      if(seen.has(frame)||Boolean(+clear)!==Boolean(+inside&&!Number(block)&&skin==='None'))
        throw Error('Inconsistent opening at frame '+frame)
      seen.add(frame)
      tally.visible+=+clear
      tally.offscreen+=1-inside
      tally.behindDebris+=+block
      tally.behindBody+=Number(skin!=='None')
      tally.headroom+=+ahead
      tally.visibleHeadroom+=clear*ahead
      tally.turns+=+turn
      if(+ahead&&!+turn){
        tally.directHeadroom++
        tally.visibleDirectHeadroom+=+clear
      }
    }
    summary.openings=tally
  }
  summary.finalEdges=skinEdges(log,legs)
  console.log(JSON.stringify(summary))
  if(check) {
    checkSkinEdges(file,summary.finalEdges,768)
    if(!summary.finalEdges.growth) throw Error(`${file} needs fibre samples throughout the collapse`)
  }
}
