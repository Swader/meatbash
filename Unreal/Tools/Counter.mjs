// Compare recorded StreetCounter runs, including Windows package logs.
import fs from 'node:fs'
import path from 'node:path'
import {checkPawSpread} from './CheckStride.mjs'
import {skinEdges,checkSkinEdges} from './SkinEdges.mjs'

const check=process.argv[2]==='--check'
const files=process.argv.slice(check?3:2)
if(!files.length) throw Error('Provide one or more Counter.log files')
const peak=values=>values.length?Math.max(...values):null
for(const file of files) {
  const log=fs.readFileSync(file,'utf8')
  const rows=pattern=>Array.from(log.matchAll(pattern),x=>x.slice(1).map(Number)).filter(([t])=>t>0)
  // Back-project the five rendered cross-section centres at FOV 77.
  // Distances are invariant under the moving eye. Ignore a closed arm
  // with less than 10 cm of either adjacent quarter visible in 3D.
  const cm=n=>+n.toFixed(1)
  const length=v=>Math.hypot(...v)
  const diff=(a,b)=>a.map((v,i)=>v-b[i])
  const focal=720/Math.tan(77*Math.PI/360)
  const arms=Array.from(log.matchAll(/Arm path ([\d.]+) (player|rival)((?: [-\d]+,[-\d]+,[-\d]+){5})/g),([,t,who,path])=>{
    const p=path.trim().split(' ').map(item=>{
      const [x,y,z]=item.split(',').map(Number)
      return [z,(x-720)*z/focal,(405-y)*z/focal]
    })
    const a=diff(p[2],p[1]),b=diff(p[3],p[2])
    if(Math.min(length(a),length(b))<10) return null
    const dot=a.reduce((n,x,i)=>n+x*b[i],0)/(length(a)*length(b))
    const turn=Math.acos(Math.max(-1,Math.min(1,dot)))*180/Math.PI
    const reach=length(diff(p[4],p[0]))
    const y=path.trim().split(' ').map(item=>+item.split(',')[1])
    return {t:+t,who,turn:+turn.toFixed(1),reach:+reach.toFixed(1),risePx:y[0]-y[4]}
  }).filter(Boolean)
  // Depth from the nearest vehicle plane. The feet can approach even
  // as the chest rebounds. Measure that motion on the posed mesh.
  const surfaces=rows(/Surface arrest ([\d.]+) core ([-.\d]+) chest ([-.\d]+) nearest ([-.\d]+) pelvis ([-.\d]+) socket ([-.\d]+) recoil ([-.\d]+) belly ([-.\d]+) feet ([-.\d]+) planted (\d+)/g)
  const panels=rows(/Shoulder panel ([\d.]+) surface ([\d.]+) cm plane ([-\d.]+) cm/g)
  const arrest=rows(/Arrest timing ([\d.]+) step ([\d.]+) approaching ([\d.]+) normal velocity ([-\d.]+) to ([-\d.]+)/g)
  const contact=rows(/Counter slam into vehicle at ([\d.]+)/g).map(([time])=>{
    const window=surfaces.filter(([t])=>t>=time-.001&&t<=time+.145)
    if(!window.length) return {time,missing:true}
    const tip=panels.filter(([t])=>t>=time-.001&&t<=time+.145)
    const [,core,chest,,, ,,,feet]=window[0]
    const after=window.reduce((best,p)=>p[8]<best[8]?p:best)
    const minimum=index=>window.reduce((best,p)=>p[index]<best[index]?p:best)
    const shoulder=minimum(2)
    const hip=minimum(4)
    // Compare the same interval from the physical contact even when
    // impact slowdown has put the recorded frames at different times.
    const n=window.findIndex(p=>p[0]>=time+.10)
    const advance=n<1?null:cm(window[n-1][1]-core+(window[n][1]-window[n-1][1])*
      ((time+.10)-window[n-1][0])/(window[n][0]-window[n-1][0]))
    const liftOff=window.findIndex(p=>p[3]>10&&p[7]>10)
    const departure=liftOff===-1?null:Math.round((window[liftOff][0]-time)*1000)
    const split=arrest.find(([t])=>t===time)
    const remaining=split?Math.round(1000*(split[1]-split[2])):null
    return {time,samples:window.length,reactionInFirstFrameMs:remaining,
      closestPanelCm:tip.length?Math.min(...tip.map(p=>p[1])):null,
      chestFollowCm:cm(chest-shoulder[2]),hipAdvanceCm:cm(window[0][4]-hip[4]),
      hipDelayMs:Math.round((hip[0]-shoulder[0])*1000),
      coreRebound100msCm:advance,firstGap10cmMs:departure,closestChestCm:Math.min(...window.map(p=>p[3])),
      closestBellyCm:Math.min(...window.map(p=>p[7])),
      shoulderAtMs:Math.round((shoulder[0]-time)*1000),hipAtMs:Math.round((hip[0]-time)*1000),
      hipFollowCm:cm(shoulder[4]-hip[4]),footFollowCm:cm(shoulder[8]-after[8]),
      footAdvanceCm:cm(feet-after[8]),chestReboundCm:cm(after[2]-chest),
      coreReboundCm:cm(after[1]-core),atMs:Math.round((after[0]-time)*1000),
      planted:window.map(p=>p[9])}
  })
  const horizontal=rows(/Fighter bounds ([\d.]+) player ([-.\d]+) ([-.\d]+) rival ([-.\d]+) ([-.\d]+)/g)
  const vertical=rows(/Vertical bounds ([\d.]+) player ([-.\d]+) ([-.\d]+) rival ([-.\d]+) ([-.\d]+)/g)
  const loads=rows(/Loaded muscle \w+ ([\d.]+) inward faces (\d+) of (\d+)/g)
  const wrists=rows(/Arm recovery ([\d.]+).*?true ([\d.]+).*?digits (\d)/g)
  const ground=rows(/Grip reaction ([\d.]+) kN ([\d.]+).*?bend ([\d.]+)/g)
  // Combine the locomotion and bracing reactions at a shared foot.
  // A rear load difference of zero alone says nothing about total load.
  const feet=new Map()
  for(const [,t,pad,force] of log.matchAll(/Pivot foot ([\d.]+) pad (\d+) (?:leg|brace) N V\(([^)]*)\)/g)) {
    const key=t+'_'+pad
    const load=feet.get(key)??{t:+t,pad:+pad,up:0}
    load.up+=Number(force.match(/Z=([-\d.]+)/)?.[1]??0)
    feet.set(key,load)
  }
  const releases=rows(/Wrist released at ([\d.]+) arc ([-.\d]+) deg speed ([.\d]+)/g)
  const catches=rows(/Wrist caught at ([\d.]+)/g).flat()
  if(!vertical.length||horizontal.length!==vertical.length||!loads.length)
    throw Error('Incomplete camera or skin log in '+file)
  // Broad screen bounds include outstretched limbs. During a grip they
  // should meet, but the rival should keep most of its frame clear.
  // This measures composition, not the number of hidden skin pixels.
  const share=([,a,b,c,d])=>d>c?Math.max(0,Math.min(b,d)-Math.max(a,c))/(d-c):0
  const projected=horizontal.map((row,i)=>{
    if(row[0]!==vertical[i][0]) throw Error('Mismatched fighter bounds in '+file)
    return {time:row[0],overlap:share(row)*share(vertical[i])}
  })
  const gripView=releases.map(([release],i)=>{
    const held=projected.filter(r=>r.time>=catches[i]&&r.time<release)
    const stacked=held.find((r,j)=>r.overlap>.5&&held[j-1]?.overlap>.5)
    return {time:catches[i],samples:held.length,peakOverlap:peak(held.map(r=>r.overlap)),stackedAt:stacked?.time??null}
  })
  const crop=list=>list.filter(([,a,b,c,d])=>a<0||b>1||c<0||d>1).map(row=>row[0])
  // Track the rival after the release. Values are in world space,
  // so a pad on a moving support can legitimately change position.
  const recoil=rows(/Recoil foot ([\d.]+) leg (\d) from (\d) held (\d) at ([-.\d]+) ([-.\d]+) ([-.\d]+) delta ([.\d]+) ([-.\d]+) step ([.\d]+)/g)
  const held=recoil.filter(r=>r[2]&&r[3])
  const recovery=recoil.length?{
    samples:recoil.length,heldSamples:held.length,
    maxPlantedTravelCm:peak(held.map(r=>r[7])),
    maxRiseOntoSupportCm:peak(recoil.filter(r=>!r[2]&&r[3]).map(r=>r[8])),
    abrupt:recoil.filter(r=>r[3]&&(r[2]&&r[7]>10||r[8]>25)).map(r=>({
      time:r[0],leg:r[1],horizontal:r[7],rise:r[8]
    }))
  }:null
  // Pair reactions with the next submitted leg pose on each turn.
  // An ankle reaching the street and a visible sole are separate checks.
  const stamps=new Map(Array.from(log.matchAll(/\[\s*(\d+)\]LogTemp: Display: Pivot ([\d.]+) angle/g),m=>[+m[1],+m[2]]))
  const clearances=new Map(rows(/Strike support (\d+) speed [^,\n]+, \d+ planted, sole clearance cm ([-.\d]+) ([-.\d]+) ([-.\d]+) ([-.\d]+)/g).map(([frame,...z])=>[frame,z]))
  const legs=new Map(),loaded=[]
  for(const [,step,leg,frame,ground,pos] of log.matchAll(/\[\s*(\d+)\]LogTemp: Display: Hindleg ([23]) frame (\d+) ground .*? height ([-.\d]+) .*? hip V\(([^)]*)\)/g)) {
    const t=stamps.get(+step),last=legs.get(leg),hip=+(pos.match(/Z=([-.\d]+)/)?.[1]??0)
    const drop=last?.frame===frame-1?cm(last.hip-hip):null
    legs.set(leg,{frame:+frame,hip})
    const load=feet.get(t?.toFixed(3)+'_'+(+leg+6))
    if(!load||load.up<50) continue
    const z=clearances.get(+frame)?.[leg]
    loaded.push({t,leg:+leg,frame:+frame,hipAboveStreetCm:cm(hip-ground),dropCm:drop,normalN:Math.round(load.up),
      soleGapCm:Number.isFinite(z)&&z!==999?z:null})
  }
  const shapes=rows(/Stroke shape ([\d.]+) brute contact (\d) pressure ([\d.]+) length ([\d.]+) elbow ([\d.]+) upper ([\d.]+) joint ([\d.]+) lower ([\d.]+) wrist ([\d.]+)/g)
    .map(([time,contact,force,length,elbow,upper,joint,lower,wrist])=>({time,contact,force,length,elbow,upper,joint,lower,wrist}))
  const extension=shapes.map(({contact,force,...pose})=>pose).sort((a,b)=>b.length-a.length)[0]
  // On withdrawal both muscle bellies still fit between the socket
  // and wrist. Stop comparing once they overlap in the short cap.
  const folding=shapes.filter(p=>p.contact&&!p.force&&p.length>p.upper+p.lower&&p.elbow>p.joint/2)
  const widest=peak(folding.map(p=>2*p.joint/(p.upper+p.lower)))
  // Match these samples to zero-based 24 fps movie frames, including
  // time dilation. A large one-frame pitch correction can occur even
  // while all skin triangles stay within the measured frame bounds.
  const lens=rows(/Lens motion (\d+) time ([\d.]+) pitch ([-.\d]+) yaw ([-.\d]+) boom ([.\d]+)/g)
  // A missed swing can drop the shoulder with the catching ankle before
  // the foot touches down. Match the leg by simulation step, even when
  // a different paw leads or the clock slows after the parry.
  const prints=new Map(rows(/Foot bulk (\d+) mask (\d+)/g))
  const fore=new Map()
  for(const [,step,leg,frame,floor,level,pos] of log.matchAll(/\[\s*(\d+)\]LogTemp: Display: Foreleg ([01]) frame (\d+) ground (\S+) height ([-.\d]+) .*? hip V\(([^)]*)\)/g)) {
    const hip=+(pos.match(/Z=([-.\d]+)/)?.[1]??0)
    fore.set(2*step+Number(leg),{frame:+frame,floor,level:+level,hip})
  }
  const clock=new Map(lens.map(([step,time])=>[step,time]))
  const missDrops=[]
  for(const [,start,t,pad,span] of log.matchAll(/\[\s*(\d+)\]LogTemp: Display: Miss step ([.\d]+) power [.\d]+ foot ([01]) travel [.\d]+ duration ([.\d]+)/g)) {
    const leg=+pad
    let last=null
    for(let i=+start;clock.has(i)&&clock.get(i)-t<=Number(span);i++) {
      const row=fore.get(2*i+leg)
      if(!row||!prints.has(row.frame)) break
      const mask=prints.get(row.frame)
      if(mask&(1<<leg)) break
      const gap=clearances.get(row.frame)?.[leg]
      if(Number.isFinite(gap)&&gap!==999&&(mask&(1<<(leg^1)))) {
        if(last&&last.frame+1===row.frame&&last.floor===row.floor&&last.level===row.level)
          missDrops.push({frame:row.frame,leg,hipCm:cm(last.hip-row.hip),soleCm:cm(last.gap-gap)})
        last={...row,gap}
      }
    }
  }
  const camera=lens.slice(1).flatMap(([step,time,pitch,yaw,boom],i)=>{
    const [prior,,y,x,d]=lens[i]
    if(step!==prior+1||prior<49) return []
    return [{frame:step-49,time,pitchDeg:cm(Math.abs(pitch-y)),
      yawDeg:cm(Math.abs(((yaw-x+540)%360)-180)),distanceCm:cm(Math.abs(boom-d))}]
  })
  const dents=rows(/Wrist compression ([\d.]+) load ([\d.]+) indent ([\d.]+) cm/g)
  // A smooth turn may still leave the opponent behind a bus.
  // Count occlusion at the actual eye, independent of the forecast.
  const sight=rows(/Traffic sight ([\d.]+) hidden (\d+)/g)
  const lock=rows(/Traffic sight ([\d.]+) hidden \d+ lockDt ([\d.]+) distant (\d) duel (\d)/g)
  const heldSeconds=test=>+lock.reduce((sum,[,dt,far,duel])=>sum+(test(far,duel)?dt:0),0).toFixed(3)
  function blocked(test) {
    let count=0,streak=null,longest=null
    for(const [t,hits] of sight) {
      if(!test(t,hits)){streak=null;continue}
      ++count
      const start=streak&&t-streak.end<.06?streak.start:t
      streak={start,end:t,span:+(t-start).toFixed(3)}
      if(!longest||streak.span>longest.span)longest=streak
    }
    return {count,longest}
  }
  const obscured=blocked((t,n)=>n>=2)
  const trunk=new Map(rows(/Traffic trunk ([\d.]+) hidden (\d+)/g))
  const paired=sight.filter(([t])=>trunk.has(t)).length
  const hidden=blocked((t,n)=>n===3&&trunk.get(t)===3)
  // A single visible shoulder can hide a long loss of the target.
  // Report majority cover and the steepest angle during that loss.
  const lost=blocked((t,n)=>trunk.has(t)&&n+trunk.get(t)>3)
  const occluded=new Set(sight.filter(([t,n])=>n+trunk.get(t)>3).map(([t])=>t))
  const steep=lens.filter(([,t])=>occluded.has(t)).sort((a,b)=>a[2]-b[2])[0]
  // A tap parry can be consumed before either arm had time to
  // open. Check the actual rendered bands, including short elbows
  // intentionally excluded from the angle measurement above.
  const exposed=new Map()
  for(const [,at,who] of log.matchAll(/Arm path ([\d.]+) (player|rival)(?: [-\d]+,[-\d]+,[-\d]+){5}/g)) {
    const time=Number(at)
    exposed.set(time,(exposed.get(time)??0)|(who==='player'?1:2))
  }
  const deflections=rows(/Palm deflection ([\d.]+) opening ([\d.]+) cm/g).map(([time,gapCm])=>({
    time,gapCm,contact:exposed.get(time)===3,
    sharedFrames:[...exposed].filter(([at,mask])=>mask===3&&at>=time&&at<time+.16).length,
  }))
  const report={
    finalEdges:skinEdges(log),
    deflections,
    traffic:sight.length?{samples:sight.length,obscured:obscured.count,longest:obscured.longest}:null,
    lock:lock.length?{samples:lock.length,seconds:heldSeconds(()=>true),distantSeconds:heldSeconds(far=>far),
      distantDuelSeconds:heldSeconds((far,duel)=>far&&duel)}:null,
    vehicleScreen:paired?{paired,hidden:hidden.count,longest:hidden.longest}:null,
    rivalView:paired?{majorityBlocked:lost.count,longest:lost.longest,lowestPitch:steep?.[2]??null}:null,
    camera:{samples:camera.length,worstPitch:camera.toSorted((a,b)=>b.pitchDeg-a.pitchDeg).slice(0,4),
      worstYaw:peak(camera.map(f=>f.yawDeg)),worstDistance:peak(camera.map(f=>f.distanceCm))},
    gripView,recovery,extension,missDrops,
    foldedArm:{samples:folding.length,widestRatio:widest===null?null:+widest.toFixed(3)},
    run:path.basename(path.dirname(file)),measurements:vertical.length,
    horizontalCrop:crop(horizontal),verticalCrop:crop(vertical),poses:loads.length,
    inverted:loads.filter(([,bad])=>bad>0).length,contact,
    impacts:rows(/Counter slam into (?:vehicle|architecture) at ([\d.]+)/g).flat(),
    // The impact log identifies the struck skin. Either fighter
    // can land the blow, and a recoiling guard is often visible too.
    strikes:Array.from(log.matchAll(/Strike seated on (\w+) vertex \d+ at ([\d.]+)/g),([,skin,at])=>{
      const time=Number(at)
      const motion=who=>{
        const trace=arms.filter(r=>r.who===who&&r.t>=time-.004&&r.t<=time+.48)
        if(!trace.length)return null
        const reach=peak(trace.map(r=>r.reach))
        const apex=trace.findIndex(r=>r.reach===reach)
        const half=trace.slice(apex+1).find(r=>r.reach<=reach*.5)
        return {reach,elbowTurnDeg:peak(trace.map(r=>r.turn)),
          halfReturnSeconds:half?+(half.t-time).toFixed(3):null,
          maxShorteningCm:peak(trace.slice(1).map((r,i)=>+(trace[i].reach-r.reach).toFixed(1)))}
      }
      return {time,skin,player:motion('player'),rival:motion('rival')}
    }),
    catches,releases:releases.map(([time,arc,speed],i)=>{
      const trace=wrists.filter(([t])=>t>=time-.05&&t<time+.35)
      const bearing=ground.filter(([t])=>t>=catches[i]&&t<=time)
      const heels=[...feet.values()].filter(f=>f.t>=catches[i]&&f.t<time&&f.pad>=8)
      const held=arms.filter(r=>r.who==='player'&&r.t>=catches[i]&&r.t<time)
      const support=loaded.filter(r=>r.t>=catches[i]&&r.t<=time)
      const pressure=dents.filter(([t])=>t>=catches[i]&&t<time)
      const loadedArm=shapes.filter(p=>p.time>=catches[i]&&p.time<time&&p.force>.3)
      return {time,arc,speed,peakDentCm:peak(pressure.map(v=>v[2])),
        gripSamples:pressure.length,loadedElbowCm:peak(loadedArm.map(v=>v.elbow)),
        thickestJointCm:peak(loadedArm.map(v=>v.joint)),
        peakHeelN:peak(heels.map(f=>Math.round(f.up))),
        loadedHips:support.length,lowestHip:support.toSorted((a,b)=>a.hipAboveStreetCm-b.hipAboveStreetCm)[0]??null,
        worstDrop:support.filter(r=>r.dropCm!==null).sort((a,b)=>b.dropCm-a.dropCm)[0]??null,
        maxWristRisePx:peak(held.map(r=>r.risePx)),peakReactionKN:peak(bearing.map(x=>x[1])),
        peakLegBend:peak(bearing.map(x=>x[2])),
        elbowTurnDeg:Object.fromEntries(['rival','player'].map(who=>[who,
          peak(arms.filter(r=>r.who===who&&r.t>=time&&r.t<=time+.35).map(r=>r.turn))])),
        maxRetractionPerSampleCm:peak(trace.slice(1).map(([,reach],k)=>+(trace[k][1]-reach).toFixed(1))),
        lastVisibleGrip:peak(trace.filter(x=>x[2]).map(x=>x[0]))}
    })
  }
  console.log(JSON.stringify(report))
  if(check) {
    // On the level street both joints must not fall through more than
    // half the maximum 18.2 cm catch arch in one 24 Hz sample before
    // bearing weight. A ledge, airborne fall or planted foot is separate.
    const snap=missDrops.find(d=>d.hipCm>9.1&&d.soleCm>9.1)
    if(snap) throw Error(file+' dropped the free foreleg with the hip at frame '+snap.frame)
    if(widest>1) throw Error(file+' lost the elbow contour between both muscle bellies on withdrawal')
    // Cover the throw and the entire aftermath at 24 frames per second.
    const frames=20*24
    // The street camera flags any turn larger than 16 degrees. Check
    // both axes, including across the +/-180 yaw seam.
    if(!camera.length||lens[0][0]!==50||lens.at(-1)[0]!==48+frames||camera.length!==frames-2)
      throw Error(`${file} needs a continuous camera trace through the last recovery`)
    checkSkinEdges(file,report.finalEdges,frames)
    // Many short edges can fan apart without a single 50 cm extension.
    const paws=checkPawSpread(log,frames)
    if(paws.issues.length) throw Error(file+' '+paws.issues[0])
    for(const block of deflections) if(!block.contact||block.sharedFrames<3)
      throw Error(`${file} lost a recoiling arm at ${block.time}`)
    for(const grip of gripView) if(grip.stackedAt!==null)
      throw Error(`${file} stacked the fighters during a catch at ${grip.stackedAt}`)
    const cut=camera.find(f=>f.yawDeg>16||f.pitchDeg>16)
    if(cut) throw Error(`${file} cut at frame ${cut.frame}, yaw ${cut.yawDeg}, pitch ${cut.pitchDeg}`)
    // The recorded duel runs at 24 Hz. Use CameraStep's maximum
    // follow rate plus the sweep margin and both endpoints' rounding.
    // A boom cut can keep both yaw and pitch almost unchanged.
    const maxBoomStep=(1470+710)/24+1+.1
    const zoom=camera.find(f=>f.distanceCm>maxBoomStep)
    if(zoom) throw Error(`${file} boom cut at frame ${zoom.frame}, change ${zoom.distanceCm} cm`)
    // These are traces from a timed dodge, catch and aimed throw.
    // A catch alone cannot show a planted turn or a real impact.
    const steps=rows(/Counter dodge ([\d.]+) grounded 1/g)
    const slams=rows(/Counter slam into (?:architecture|vehicle) at ([\d.]+) work ([\d.]+) J arrest ([\d.]+)/g)
    const ok=report.releases.some((r,i)=>{
      const at=catches[i]
      return steps.some(([step])=>step<at&&at<r.time)&&r.arc>0&&r.speed>0&&
        r.peakHeelN>0&&r.gripSamples>0&&r.peakDentCm>0&&
        slams.some(([t,joules,arrest])=>r.time<t&&t<(catches[i+1]??Infinity)&&joules>0&&arrest>0)
    })
    if(!ok) throw Error(`${file} needs a supported dodge, a loaded grip and a throw arrested on a solid target`)
  }
}

