// Report nested CPU scopes during the slowest step in a street profile.
// Use the timing interval between step starts, as in FStreet::Step.
import fs from 'node:fs'
import path from 'node:path'
import {createInterface} from 'node:readline'

const dir=process.argv[2]
if(!dir)throw Error('Provide the folder exported by Insights.ps1 -Mode Profile')
const source=file=>path.join(dir,file+'.csv')
const rows=file=>fs.readFileSync(source(file),'utf8').trim().split(/\r?\n/).slice(1)
const threads=new Map(rows('Threads').map(row=>{const [id,name]=row.split(',');return [+id,name]}))
const timers=new Map()
for(const row of rows('Names')){
  const m=row.match(/^(\d+),[^,]*,("(?:[^"]|"")*"|[^,]*)/)
  if(m) timers.set(+m[1],m[2].replace(/^"|"$/g,'').replaceAll('""','"'))
}
const steps=[],long=[]
const lines=createInterface({input:fs.createReadStream(source('Events')),crlfDelay:Infinity})
for await(const line of lines){
  const [thread,id,start,end,depth]=line.split(',').map(Number)
  const name=timers.get(id)
  if(name==='Meatbash_Street_Step')steps.push(start)
  if(end-start>=.002) long.push({thread:threads.get(thread)??thread,name:name??id,start,end,depth})
}
steps.sort((a,b)=>a-b)
if(steps.length<480)throw Error('Expected the entire street run, got '+steps.length+' step starts')
const ms=s=>Math.round(s*1e5)/100
const frames=steps.slice(120,480).map((end,i)=>{
  const start=steps[i+119]
  return {frame:i+121,start,end,ms:ms(end-start)}
}).sort((a,b)=>b.ms-a.ms)
console.log('Slowest street intervals (ms)',frames.slice(0,5).map(f=>[f.frame,f.ms]))
const frame=frames[0]
const active=long.map(e=>({...e,overlap:Math.min(e.end,frame.end)-Math.max(e.start,frame.start)}))
  .filter(e=>e.overlap>.002&&!String(e.thread).includes('Frames')).sort((a,b)=>b.overlap-a.overlap||b.depth-a.depth)
for(const name of new Set(active.map(e=>e.thread))){
  const events=active.filter(e=>e.thread===name)
  if(!/GameThread|RHIThread|RenderThread|^GPU/.test(name)&&!events.some(e=>/PSO|Compile|Shader|[Pp]ipeline|[Ll]oadPackage/.test(e.name)))continue
  console.log(name,events.slice(0,9).map(e=>ms(e.overlap)+' '+e.name).join(' / '))
}
