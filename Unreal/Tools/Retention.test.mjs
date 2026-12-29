import test from 'node:test'
import assert from 'node:assert/strict'
import fs from 'node:fs'
import path from 'node:path'
import {collect} from './Retention.mjs'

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
    add('Evidence/Windows'+n+'/Breach.mp4','x'.repeat(1100))
    if(n!==2)add('Evidence/Windows'+n+'/PackageBreach.log','-StreetBreach')
    add('Evidence/Windows'+n+'/Family.mp4')
    add('Evidence/Windows'+n+'/FailedEscape.mp4')
    add('Evidence/Windows'+n+'/PackageCollapse.log','-StreetCollapse')
  }
  add('Evidence/Windows11/Breach.mp4','short')
  add('Evidence/Windows11/PackageBreach.log','-StreetBreach')
  add('Evidence/Windows12/Breach.mp4','x'.repeat(1100))
  add('Evidence/Windows12/PackageBreach.log','-StreetCover')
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
  assert.throws(()=>collect(base,{...config,builds:0},future))
})
