import test from 'node:test'
import assert from 'node:assert/strict'
import fs from 'node:fs'
import path from 'node:path'
import {collect} from './Retention.mjs'

// Build only the MP4 envelope used by the selector.
function take(seconds=12){
  function box(type,...contents){
    const b=Buffer.concat([Buffer.alloc(8),...contents])
    b.writeUInt32BE(b.length)
    b.write(type,4)
    return b
  }
  const clock=Buffer.alloc(100)
  clock.writeUInt32BE(48000,12)
  clock.writeUInt32BE(48000*seconds,16)
  const track=box('trak',box('tkhd',Buffer.alloc(84)))
  return Buffer.concat([box('ftyp',Buffer.from('isom'),Buffer.alloc(20)),
    box('moov',box('mvhd',clock),track,track,box('udta')),box('free'),box('mdat',Buffer.alloc(1200))])
}

test('prune only old generated payloads and repeated captures', t=>{
  const base=fs.mkdtempSync(path.join(import.meta.dirname,'retention-test-'))
  const files=[],dirs=new Set([base])
  t.after(()=>{
    for(const f of files)fs.unlinkSync(f)
    for(const dir of [...dirs].sort((a,b)=>b.length-a.length))fs.rmdirSync(dir)
  })
  function add(name,text='record'){
    const file=path.join(base,name)
    assert(file.startsWith(base+path.sep))
    for(let d=path.dirname(file);d!==base;d=path.dirname(d))dirs.add(d)
    fs.mkdirSync(path.dirname(file),{recursive:true})
    if(name.endsWith('.log')&&text.startsWith('-Street'))text='LogInit: Command Line: '+text
    fs.writeFileSync(file,text,{flag:'wx'})
    files.push(file)
  }
  for(const n of [1,2,3,4,5,6,7,8,9,10]){
    const p='Builds/Continuity'+n+'/Windows/'
    for(const a of ['Debug','NonUFS','UFS'])add(p+'Manifest_'+a+'Files_Win64.txt','Meatbash/Binaries/Win64/Meatbash.exe\tdate\n')
    add(p+'Meatbash.exe')
    add(p+'Meatbash/Binaries/Win64/Meatbash.exe')
    add(p+'Meatbash/Binaries/Win64/Personal.dll')
    for(const f of ['global.utoc','global.ucas','Meatbash-Windows.pak','Meatbash-Windows.utoc','Meatbash-Windows.ucas'])
      add(p+'Meatbash/Content/Paks/'+f,n===10&&f==='Meatbash-Windows.utoc'?'':'payload')
    add(p+'Meatbash/Saved/Tests/BellStreet.bin')
    if(n===1)add(p+'Meatbash/Saved/Crashes/diagnostics.txt')
    if(n===4)add(p+'Meatbash/Saved/SaveGames/BellStreet.bin')
    if(n!==3)for(const f of ['Street.cpp','Meatbash.Build.cs'])add('Saved/Release'+n+'Source/Source/Meatbash/'+f)
    add('Evidence/Windows'+n+'/Breach.mp4',take())
    if(n!==2)add('Evidence/Windows'+n+'/PackageBreach.log','-StreetBreach')
    add('Evidence/Windows'+n+'/Family.mp4')
    add('Evidence/Windows'+n+'/FailedEscape.mp4')
    add('Evidence/Windows'+n+'/PackageCollapse.log','-StreetCollapse')
  }
  add('Evidence/Windows11/Breach.mp4','short')
  add('Evidence/Windows11/PackageBreach.log','-StreetBreach')
  add('Evidence/Windows12/Breach.mp4',take())
  add('Evidence/Windows12/PackageBreach.log','-StreetCover')
  // The fake future makes both the incomplete candidates and the
  // newer would-be successors cold, independent of the age guard.
  function breach(n,bytes) {
    add('Evidence/Windows'+n+'/Breach.mp4',bytes)
    add('Evidence/Windows'+n+'/PackageBreach.log','-StreetBreach')
  }
  const truncated=take().subarray(0,-1)
  breach(0,truncated)
  breach('1a',take(9))
  breach(13,truncated)
  breach(14,take(9))
  breach(15,'x'.repeat(1100))
  const unsealed=take()
  unsealed.writeUInt32BE(0,unsealed.indexOf('mdat')-4)
  breach(16,unsealed)
  const broken=take()
  broken.writeUInt32BE(0,broken.indexOf('trak')-4)
  breach(17,broken)
  breach(18,Buffer.concat([take(),Buffer.alloc(1)]))
  add('Evidence/Highlights/meatbash-highlights.mp4')
  add('Saved/ReferenceReview/Breach.mp4')
  const config={builds:4,takes:3,pinnedBuilds:['Continuity2'],pinnedTakes:['Windows4/Breach.mp4'],pinnedEvidence:['Windows3']}
  const future=Date.now()+240000
  assert.equal(collect(base,config).plan.length,0)
  const {plan}=collect(base,config,future)
  const packages=plan.filter(p=>p.category==='package')
  assert.deepEqual([...new Set(packages.map(p=>p.anchor))],['Continuity5'])
  assert.equal(packages.length,7)
  assert(packages.every(p=>/Meatbash\.exe$|\/Content\/Paks\//.test(p.file)))
  assert.deepEqual(plan.filter(p=>p.category==='replay').map(p=>p.file),[7,6,5,1].map(n=>'Evidence/Windows'+n+'/Breach.mp4'))
  assert(!plan.some(p=>/Highlights|Saved\/|SaveGames|Family|ReferenceReview|Tests|Personal/.test(p.file)))
  for(const n of [1,2,3,4,5]){
    const p='Evidence/Living'+n+'/Crossing/'
    add(p+'Controls.mp4',take(n===5?12:17))
    add(p+'PackageControls.log','-StreetControls -StreetCrossing')
  }
  const crossing=collect(base,config,future).plan.filter(p=>p.file.endsWith('/Controls.mp4'))
  assert.deepEqual(crossing.map(p=>p.file),['Evidence/Living1/Crossing/Controls.mp4'])
  // Capture route is in the Unreal command line even when every
  // launch uses the same folder and file name.
  function replay(n,mode,flags){
    const p='Evidence/Windows'+n+'/'
    add(p+mode+'.mp4',take())
    add(p+'Package'+mode+'.log',flags)
  }
  for(const n of [20,21,22,23]){
    replay(n,'Controls','-StreetControls -StreetLeap')
    replay(n+4,'Controls',n%2?'-StreetCorner -StreetControls':'-StreetControls -StreetLimbSweep -StreetCorner')
    replay(n+8,'Controls',n%2?'-StreetHatch -StreetSnack -StreetControls':'-StreetControls -StreetSnack -StreetHatch')
    replay(n,'Arrival','-StreetArrival -StreetObserve=0')
    replay(n+4,'Arrival','-StreetArrival -StreetObserve=1')
    replay(n+8,'Arrival','-StreetArrival -StreetTuning="local mix.txt"')
  }
  replay(32,'Controls','-StreetControls -StreetHatch')
  replay(33,'Controls','-StreetControlsExtra -StreetLeap')
  replay(34,'Controls','LogInit: Command Line: -StreetCover\nLogTemp: -StreetControls -StreetLeap')
  replay(35,'Controls','LogTemp: -StreetControls -StreetLeap')
  const variants=collect(base,config,future).plan.filter(p=>/^Evidence\/Windows\d+\/(Controls|Arrival)\.mp4$/.test(p.file))
  assert.deepEqual(variants.map(p=>p.file).sort(),[
    'Evidence/Windows20/Arrival.mp4','Evidence/Windows20/Controls.mp4',
    'Evidence/Windows24/Arrival.mp4','Evidence/Windows24/Controls.mp4',
    'Evidence/Windows28/Controls.mp4'
  ])
  add('PROGRESS.md','- Item PASS on Windows20. Reviewed in the game camera.\n')
  assert(!collect(base,config,future).plan.some(p=>p.file.startsWith('Evidence/Windows20/')))
  assert.throws(()=>collect(base,{...config,builds:0},future))
})
