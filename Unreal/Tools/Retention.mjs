// Opt-in local playtest retention. No profile means no automatic pruning.
// Only generated UE payloads and repeatable capture modes are candidates.
import fs from 'node:fs'
import path from 'node:path'
import {createHash} from 'node:crypto'
import {execFileSync} from 'node:child_process'
import {pathToFileURL} from 'node:url'

const root=path.resolve(import.meta.dirname,'..')
const version=/^(Continuity|Living|Windows)(\d+)([a-z]?)$/
// Keep the existing repeatable routes with known Encode.ps1 durations.
// Blocked is an unreproduced outcome, with no encoder mode of its own.
const takeSeconds={Arrival:12,BellStreet:12,Breach:12,Collapse:32,Controls:12,Counter:12,Crowd:20,Fauna:60,
  Cover:12,Flood:9,Forms:17,Glides:12,Masonry:9,Raid:28,Sidewalk:9,Surge:9,Titan:9,Wings:9,Wreck:9}
const cooked=/^Meatbash\/Content\/Paks\/(Meatbash-Windows\.(ucas|utoc|pak)|global\.(ucas|utoc))$/
const generated=/^(Engine\/(Binaries|Content|Extras|Plugins)\/|Meatbash\/Binaries\/Win64\/).+\.(exe|dll|html|pdb|ttf|tps|json)$/
const slash=s=>s.split(path.sep).join('/')
const rel=(a,b)=>slash(path.relative(a,b))
const same=(a,b)=>path.resolve(a)===path.resolve(b)

function safe(base,p) {
  const relative=path.relative(base,p)
  if(!relative||relative.startsWith('..')||path.isAbsolute(relative))throw Error('Path outside retention root '+p)
  let prefix=base
  for(const name of relative.split(path.sep)){
    prefix=path.join(prefix,name)
    if(fs.lstatSync(prefix).isSymbolicLink())throw Error('Link in retention path '+prefix)
  }
  if(!same(fs.realpathSync.native(p),p))throw Error('Redirected path '+p)
}
function *files(dir) {
  for(const e of fs.readdirSync(dir,{withFileTypes:true})){
    const p=path.join(dir,e.name)
    if(e.isDirectory()&&!e.isSymbolicLink())yield* files(p)
    else if(e.isFile()&&!e.isSymbolicLink())yield p
  }
}
function revisions(folder,prefix){
  return fs.readdirSync(folder,{withFileTypes:true}).filter(e=>e.isDirectory()&&!e.isSymbolicLink()&&e.name.startsWith(prefix)&&version.test(e.name))
    .map(e=>e.name).sort((a,b)=>b.localeCompare(a,'en',{numeric:true}))
}
// Encode.ps1 writes an isom +faststart file with video and audio.
// A failed encode must neither retire an older take nor be retired.
// Bound the metadata read and leave unfamiliar layouts untouched.
function completedTake(file,seconds){
  let fd
  try{
    fd=fs.openSync(file,'r')
    const stat=fs.fstatSync(fd,{bigint:true}),size=Number(stat.size)
    if(!stat.isFile()||size<=1000)return
    const head=Buffer.allocUnsafe(Math.min(size,65536))
    if(fs.readSync(fd,head,0,head.length,0)!==head.length)return
    let pos=0
    function box(type,min=8){
      if(pos+8>head.length||head.toString('latin1',pos+4,pos+8)!==type)return false
      const length=head.readUInt32BE(pos)
      if(length<min||pos+length>head.length)return false
      pos+=length
      return true
    }
    if(!box('ftyp',16)||head.toString('latin1',8,12)!=='isom')return
    const mvhd=pos+8
    if(!box('moov'))return
    const end=pos
    pos=mvhd
    if(!box('mvhd',108)||pos!==mvhd+108||head[mvhd+8]!==0)return
    const scale=head.readUInt32BE(mvhd+20)
    if(!scale||head.readUInt32BE(mvhd+24)!==scale*seconds)return
    if(!box('trak',16)||!box('trak',16)||(pos<end&&!box('udta'))||pos!==end)return
    box('free')
    if(pos+8>head.length||head.toString('latin1',pos+4,pos+8)!=='mdat')return
    const length=head.readUInt32BE(pos)
    if(length<=8||pos+length!==size)return
    const current=fs.lstatSync(file,{bigint:true})
    if(current.ino===stat.ino&&current.mtimeNs===stat.mtimeNs&&current.size===stat.size)return stat
  }catch{return}
  finally{if(fd!==undefined)fs.closeSync(fd)}
}

export function collect(base,config,now=Date.now()){
  const at=(...parts)=>path.join(base,...parts)
  const keep=config.builds,limit=config.takes
  if(!Number.isInteger(keep)||keep<3||!Number.isInteger(limit)||limit<2)throw Error('Unsafe retention count')
  const builds=at('Builds'),evidence=at('Evidence'),saved=at('Saved')
  for(const dir of [builds,evidence,saved])safe(base,dir)
  const plan=[],retired=new Set(),pins=new Set(config.pinnedBuilds),active=new Set(config.pinnedTakes)
  const protect=new Set(config.pinnedEvidence)
  const progress=at('PROGRESS.md')
  if(fs.existsSync(progress)){
    safe(base,progress)
    for(const line of fs.readFileSync(progress,'utf8').split(/\r?\n/)){
      if(!/\bPASS\b/.test(line))continue
      for(const name of line.match(/\b(?:Windows|Living)\d+[a-z]?\b/g)??[])protect.add(name)
    }
  }
  function offer(file,category,anchor,stat=fs.lstatSync(file,{bigint:true})) {
    if(!stat.isFile()||stat.size<=0n||Number(stat.mtimeMs)>now-120000)return
    plan.push({file:rel(base,file),category,anchor,size:Number(stat.size),identity:String(stat.ino),mtime:String(stat.mtimeNs)})
  }
  // Incomplete cooks never displace a usable build. A named player's save
  // pins its package, even when the save is only present in a subdirectory.
  const editions=revisions(builds,'Continuity')
  let kept=0
  for(const name of editions){
    const product=at('Builds',name,'Windows'),id=name.slice(10)
    if(!fs.existsSync(product))continue
    safe(builds,product)
    const win=s=>path.join(product,s)
    const projectSource=at('Saved','Release'+id+'Source','Source','Meatbash')
    // Never touch an in-progress or failed candidate newer than the
    // oldest protected package, even when some files already exist.
    if(kept<keep){
      const payload=['Meatbash.exe','Meatbash/Binaries/Win64/Meatbash.exe',
        ...['global.utoc','global.ucas','Meatbash-Windows.pak','Meatbash-Windows.utoc','Meatbash-Windows.ucas']
          .map(p=>'Meatbash/Content/Paks/'+p)]
      if(payload.every(p=>{
        const info=fs.lstatSync(win(p),{throwIfNoEntry:false})
        return info?.isFile()&&info.size>0
      }))kept++
      continue
    }
    if(pins.has(name)||fs.existsSync(win('Meatbash/Saved/SaveGames'))||fs.existsSync(win('Meatbash/Saved/Crashes'))||
      !fs.existsSync(path.join(projectSource,'Street.cpp'))||!fs.existsSync(path.join(projectSource,'Meatbash.Build.cs')))continue
    const manifests=['NonUFS','Debug','UFS'].map(k=>win('Manifest_'+k+'Files_Win64.txt'))
    if(!manifests.every(m=>fs.existsSync(m)&&fs.statSync(m).isFile()))continue
    const parts=new Set(manifests.flatMap(p=>fs.readFileSync(p,'utf8').split(/\r?\n/).map(x=>x.split('\t')[0].replaceAll('\\','/'))))
    if(!parts.has('Meatbash/Binaries/Win64/Meatbash.exe'))continue
    retired.add(name)
    for(const file of files(product)){
      const r=rel(product,file)
      if(r==='Meatbash.exe'||cooked.test(r)||(generated.test(r)&&parts.has(r)))offer(file,'package',name)
    }
  }
  // Keep the latest repetitions per route separately for editor and package.
  // Never infer that a personal video is disposable just from its extension.
  const slots=new Map()
  for(const kind of ['Windows','Living']){
    for(const name of revisions(evidence,kind)){
      const dir=path.join(evidence,name)
      if(protect.has(name))continue
      const takes=[...files(dir)].filter(p=>path.extname(p)==='.mp4')
      for(const p of takes){
        const shot=rel(evidence,p),file=path.basename(p,'.mp4')
        if(active.has(shot)||!Object.hasOwn(takeSeconds,file))continue
        const mode=file==='BellStreet'?'Film':file
        const location=path.dirname(p)
        const route=rel(dir,location)
        if(route&&!/^(Opening|Controls|Glide|Corner|Surge|Arrival|Counter|Breach|Cover|Latch|Climb|Cable|Wings|Shield|Crossing|Circuit|Gait|GiantGait|GiantStrikes|Duel|Defence|Crowd8|Crowd100|Crowd32000|StriderClimb|MawClimb|Leap|Hang|Flank|Kick|Traverse|Pendulum|Wet|Dry)$/.test(route))continue
        const log=[mode,'Package'+mode,mode+'Engine',file,'Package'+file].map(n=>path.join(location,n+'.log')).find(f=>fs.existsSync(f)&&fs.statSync(f).isFile())
        if(!log)continue
        let seconds=takeSeconds[file],variant
        const size=fs.statSync(log).size
        const fd=fs.openSync(log,'r')
        try{
          const head=Buffer.alloc(Math.min(size,65536))
          fs.readSync(fd,head,0,head.length,0)
          // A single Controls.mp4 path can be the corner, leap, hatch or
          // another route. Only trust the actual launch, never later log text.
          const line=head.toString().match(/^LogInit: Command Line: (.*)$/m)?.[1]
          if(!line)continue
          const flags=line.toLowerCase().split(/\s+/).filter(a=>a.startsWith('-street'))
          // A custom tuning file can change in place. Keep those takes.
          if(!flags.includes('-street'+mode.toLowerCase())||flags.some(a=>a.startsWith('-streettuning')))continue
          if(mode==='Crowd'){
            const duration=Number(line.match(/(?:^|\s)-CrowdSeconds=(\d+)(?:\s|$)/i)?.[1])
            const mass=line.match(/(?:^|\s)-CrowdMass=(8|100|32000)(?:\s|$)/i)?.[1]
            if(!mass||route!=='Crowd'+mass||!Number.isInteger(duration)||duration<4||duration>120)continue
            seconds=duration
          }
          if(mode==='Controls'&&flags.includes('-streetcrossing'))seconds=17
          if(mode==='Controls'&&(flags.includes('-streetcircuit')||flags.includes('-streetgait')||flags.includes('-streetduel')))seconds=60
          if(mode==='Controls'&&flags.includes('-streetgiantgait'))seconds=20
          if(mode==='Controls'&&flags.includes('-streetdefence'))seconds=90
          variant=flags.filter(a=>a!=='-streetlimbsweep').sort().join(' ')
        }finally{fs.closeSync(fd)}
        // Keep the original shoulder recording separate from the district run.
        let movie=completedTake(p,seconds)
        if(!movie&&['Titan','Masonry','Counter'].includes(mode)){
          for(const duration of mode==='Titan'?[34,48]:[20]){
            seconds=duration
            movie=completedTake(p,seconds)
            if(movie)break
          }
        }
        if(!movie)continue
        const label=kind+'/'+route+'/'+file+'/'+seconds+'/'+variant
        const count=1+(slots.get(label)??0)
        slots.set(label,count)
        if(count<=limit)continue
        offer(p,'replay',name,movie)
      }
    }
  }
  // Archives contain generated payloads from older playtests. Never
  // discard a mixed archive, a crash build or an unrecognised format.
  const archives=at('Saved','ArchivedSymbols')
  if(fs.existsSync(archives)){
    safe(saved,archives)
    for(const entry of fs.readdirSync(archives)){
      if(!/^(Debug|Content|Games|RetiredPlaytests)-\d+-\d+\.tar\.zst$/.test(entry))continue
      const file=path.join(archives,entry),index=file.slice(0,-3)+'json'
      if(!fs.existsSync(index))continue
      safe(saved,index)
      const info=JSON.parse(fs.readFileSync(index,'utf8').replace(/^\uFEFF/,''))
      const paths=Object.keys(info.symbols??info.containers??info.products??{})
      if(info.file!==entry||!/^[a-f0-9]{64}$/i.test(info.sha256)||!paths.length)continue
      if(!paths.every(p=>{
        const [,name,platform,...rest]=p.split('/')
        return p.startsWith('Builds/')&&retired.has(name)&&platform==='Windows'&&
          !fs.existsSync(at('Builds',name,'Windows','Meatbash','Saved','Crashes'))&&
          (cooked.test(rest.join('/'))||/^(Meatbash\/Binaries\/Win64\/)?Meatbash\.(exe|pdb)$/.test(rest.join('/')))
      }))continue
      offer(file,'compiledArchive',info.sha256)
    }
  }
  // Derived review previews and redundant Insights exports, never the
  // trace itself, tuning, saved worlds, source snapshots or raw artwork.
  for(const name of fs.readdirSync(saved)){
    const file=path.join(saved,name)
    if(/^Review-\d{13}\.jpg$/.test(name)&&now-fs.lstatSync(file).mtimeMs>36*3600000)offer(file,'preview',name)
    if(/^(Trace|Insights)\d+$/.test(name)&&fs.existsSync(path.join(file,'Market.utrace'))){
      safe(saved,file)
      for(const report of ['Events.csv','Names.csv','Timers.csv','Threads.csv']){
        const csv=path.join(file,report)
        if(fs.existsSync(csv)&&now-fs.lstatSync(csv).mtimeMs>24*3600000)offer(csv,'export',name)
      }
    }
  }
  return {plan,retired}
}
function gameActive(){
  // No package pruning while a player or an automated run is using it.
  const result=execFileSync('powershell.exe',['-NoProfile','-NonInteractive','-Command',
    "$ErrorActionPreference='Stop'; @(Get-Process|Where-Object {$_.ProcessName -like 'Meatbash*'}).Count"],
    {encoding:'utf8',windowsHide:true}).trim()
  if(!/^\d+$/.test(result))throw Error('Cannot determine active playtests')
  return result!=='0'
}
// Encode.ps1 has already checked the capture window of each input file.
// Only the exact set from that invocation can be retired. Re-open both
// streams and decode the entire movie before touching its source frames.
function retireCapture(config,[folder,output,seconds,ffmpeg]){
  if(config.retireEncodedFrames!==true||!folder||gameActive())return
  const dir=path.resolve(folder),movie=path.resolve(output),frames=Number(seconds)*24
  if(!Number.isSafeInteger(frames)||frames<=0||frames>24*300)return
  const capture=/^(?:Builds\/(Continuity\d+[a-z]?)\/Windows\/Meatbash\/)?Saved\/(\w+)$/.exec(rel(root,dir))
  if(!capture||config.pinnedBuilds.includes(capture[1]))return
  const mode=capture[2]==='Film'?'BellStreet':capture[2]
  if(!Object.hasOwn(takeSeconds,mode)||path.basename(movie)!==mode+'.mp4')return
  const target=rel(root,movie)
  if(capture[1]?!target.startsWith('Evidence/Windows'+capture[1].slice(10)+'/'):
    !/^Evidence\/Living\d+[a-z]?\//.test(target))return
  safe(root,dir)
  safe(root,movie)
  const names=['Mix.wav',...Array.from({length:frames},(_,i)=>String(i+1).padStart(4,'0')+'.png')]
  if(fs.readdirSync(dir).length!==names.length)return
  const identity=p=>{
    safe(root,p)
    const s=fs.lstatSync(p,{bigint:true})
    if(!s.isFile()||s.nlink!==1n||!s.size)throw Error('Unexpected capture '+p)
    return [s.ino,s.size,s.mtimeNs].join('/')
  }
  const sources=names.map(name=>path.join(dir,name)),original=sources.map(identity)
  const id=identity(movie),written=fs.statSync(movie).mtimeMs
  if(sources.some(p=>fs.statSync(p).mtimeMs>written))return
  const outputLog=execFileSync(ffmpeg,['-nostdin','-v','error','-xerror','-i',movie,
    '-map','0:v:0','-map','0:a:0','-progress','pipe:1','-f','null','-'],{encoding:'utf8',windowsHide:true})
  const decoded=Number([...outputLog.matchAll(/^frame=(\d+)/gm)].at(-1)?.[1])
  if(!outputLog.includes('progress=end')||decoded!==frames)throw Error('Incomplete decode '+movie)
  if(gameActive()||identity(movie)!==id||sources.some((p,i)=>identity(p)!==original[i]))return
  const receipts=path.join(root,'Saved','Retention')
  fs.mkdirSync(receipts,{recursive:true})
  safe(root,receipts)
  fs.writeFileSync(path.join(receipts,'Encoded-'+Date.now()+'.json'),
    JSON.stringify({source:rel(root,dir),movie:rel(root,movie),id,decoded,original}),{flag:'wx'})
  for(const [i,p] of sources.entries()){
    if(identity(p)!==original[i])throw Error('Changed capture '+p)
    fs.unlinkSync(p)
  }
  console.log('Verified and retired',decoded,'raw frames and master mix for',rel(root,movie))
}
async function archiveDigest(file){
  const hash=createHash('sha256')
  for await (const chunk of fs.createReadStream(file))hash.update(chunk)
  return hash.digest('hex')
}
export async function prune(base,config,apply=false){
  if(!same(fs.realpathSync.native(base),base)||!same(config.root,base))throw Error('Local retention profile belongs to a different project')
  const {plan}=collect(base,config)
  const totals={}
  let bytes=0
  for(const item of plan){
    const t=totals[item.category]??={files:0,bytes:0}
    t.files++
    t.bytes+=item.size
    bytes+=item.size
  }
  console.log(apply?'Scheduled':'Dry run',totals,'logical bytes',bytes)
  if(!apply||!plan.length)return
  if(gameActive()){
    console.log('Active playtest. Deferring cleanup until next build or capture.')
    return
  }
  const folder=path.join(base,'Saved','Retention')
  fs.mkdirSync(folder,{recursive:true})
  safe(base,folder)
  const lock=path.join(folder,'prune.lock')
  const handle=fs.openSync(lock,'wx')
  const stamp=Date.now(),report=path.join(folder,stamp+'.jsonl')
  const free=()=>{const v=fs.statfsSync(base);return v.bavail*v.bsize}
  const before=free()
  let removed=0
  try{
    // Check paths and identities again at the point of use. No directory
    // deletion, globs, link targets or paths read from an archive manifest.
    for(const entry of plan){
      const file=path.join(base,entry.file)
      safe(base,file)
      if(entry.category==='compiledArchive'&&await archiveDigest(file)!==entry.anchor)
        throw Error('Archive changed '+file)
      const stat=fs.lstatSync(file,{bigint:true})
      if(!stat.isFile()||String(stat.ino)!==entry.identity||String(stat.mtimeNs)!==entry.mtime||Number(stat.size)!==entry.size)
        throw Error('File changed '+file)
      if(entry.category==='package'&&['SaveGames','Crashes'].some(d=>fs.existsSync(path.join(base,'Builds',entry.anchor,'Windows','Meatbash','Saved',d))))
        throw Error('Save or crash folder appeared in '+entry.anchor)
      if(entry.category==='replay')fs.appendFileSync(path.join(folder,'recordings.jsonl'),JSON.stringify(entry)+'\n')
      fs.unlinkSync(file)
      fs.appendFileSync(report,JSON.stringify(entry)+'\n')
      removed++
    }
  }finally{
    const result={before,after:free(),removed,planned:plan.length}
    fs.writeFileSync(report+'.summary.json',JSON.stringify(result))
    fs.closeSync(handle)
    fs.unlinkSync(lock)
    console.log(report,result)
    if(totals.replay&&fs.existsSync(path.join(base,'Evidence','Compare.html')))
      execFileSync(process.execPath,[path.join(base,'Tools','Compare.mjs')],{cwd:base,stdio:'inherit',windowsHide:true})
  }
}
if(process.argv[1]&&pathToFileURL(process.argv[1]).href===import.meta.url){
  const profile=path.join(root,'Saved','Retention.json')
  if(fs.existsSync(profile)){
    safe(root,profile)
    const config=JSON.parse(fs.readFileSync(profile,'utf8'))
    await prune(root,config,['--apply','--automatic'].includes(process.argv[2]))
    if(process.argv[2]==='--automatic')retireCapture(config,process.argv.slice(3))
  }else console.log('No local retention profile. No files selected.')
}
