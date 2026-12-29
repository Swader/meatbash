export const quantile=(values,fraction)=>{
  const sorted=values.filter(Number.isFinite).sort((a,b)=>a-b)
  if(!sorted.length)return null
  const p=(sorted.length-1)*fraction
  const a=sorted[Math.floor(p)],b=sorted[Math.ceil(p)]
  return +(a+(b-a)*(p-Math.floor(p))).toFixed(6)
}

export function checkSkinEdges(file,edge,frames) {
  if(!edge?.continuous||edge.samples!==frames) throw Error(`${file} needs one skin edge sample per frame`)
  if(edge.added50cm) throw Error(`${file} stretched the skin by 50 cm or more on frame ${edge.peak.frame}`)
  if(edge.growth&&!edge.growth.continuous) throw Error(`${file} has missing or invalid fibre samples`)
  if(edge.growth?.added50cm) throw Error(`${file} stretched a fibre by 50 cm or more on frame ${edge.growth.peak.frame}`)
}

export function skinEdges(log) {
  // Match a corner to its own unloaded edge. A long natural edge
  // on the membrane is different from a short edge left behind on steel.
  const finalEdges = Array.from(log.matchAll(/Final edge (-?\d+) initial ([.\d]+) proposed ([.\d]+) delivered ([.\d]+) a (\d+) b (\d+) bone (\d+)[^\r\n]* finish (\S+)/g),
    ([,frame,old,free,span,a,b,bone,surface])=>({frame:+frame,old:+old,free:+free,span:+span,a:+a,b:+b,bone:+bone,surface}))
    .filter(x=>x.frame>0)
  if(finalEdges.length) {
    const changes=Array.from(log.matchAll(/Fibre growth (\d+) cm (\S+) a (\d+) b (\d+)/g),
      ([,f,cm,a,b])=>({frame:+f,cm:+cm,a:+a,b:+b})).filter(s=>s.frame>0)
    const growth=changes.length?{
      samples:changes.length,
      continuous:changes.length===finalEdges.length&&changes.every((s,i)=>s.frame===i+1&&Number.isFinite(s.cm)),
      peak:changes.reduce((a,b)=>a.cm>=b.cm?a:b),
      added50cm:changes.filter(s=>s.cm>=50).length
    }:null
    const change=finalEdges.map(x=>x.span-x.free)
    let streak=0,previous=-1,longest=null
    const contacts={}
    for(const {frame,span,free,surface} of finalEdges) {
      if(span-free<50)continue
      contacts[surface]=(contacts[surface]??0)+1
      streak=frame===previous+1?streak+1:1
      previous=frame
      if(!longest||streak>longest.frames)longest={end:frame,frames:streak}
    }
    const peak=finalEdges.reduce((a,b)=>a.span-a.free>=b.span-b.free?a:b)
    return {growth,samples:change.length,continuous:finalEdges.every((r,i)=>r.frame===i+1),addedCm95:quantile(change,.95),peak,
      added50cm:change.filter(x=>x>=50).length,longest,contacts}
  }
  return null
}
