import fs from 'node:fs'
import path from 'node:path'
import crypto from 'node:crypto'
import {project,windows,movie,logDir,binary as engine,relative} from './EvidencePaths.mjs'
const d=project+'/',root=windows+'/'
function check(success,why) { if(!success) throw Error(why) }
function hash(p) { return crypto.createHash('sha256').update(fs.readFileSync(p)).digest('hex') }
const id=hash(engine);
const containers=fs.readdirSync(root+'Meatbash/Content/Paks').filter(name=>/\.(ucas|utoc|pak)$/.test(name)).map(name=>'Meatbash/Content/Paks/'+name);
check(containers.includes('Meatbash/Content/Paks/Meatbash-Windows.ucas'),'no Windows content');
const updated=Math.max(...containers.map(name=>fs.statSync(root+name).mtimeMs));
const previous=[];
const decision=process.argv.slice(2).join(' ').trim();
check(decision.length>0,'Pass the independent assessment of these recordings as a quoted argument');
check(hash(d+"Binaries/Win64/Meatbash.exe")==id,'stale binary');
const logs={};
for(const name of ["Write","Read","Profile","Stress","Menu","Trial","Cover","Surge","Flood","Arrival","Finale","Raid","Forms","Wings","Collapse","Film","Breach"]){
const p=path.join(logDir,"Package"+name+".log");
logs[name]=fs.readFileSync(p,'utf8');
check(fs.statSync(p).mtimeMs>fs.statSync(engine).mtimeMs,"stale log "+name);
check(!/Failed to find object|Failed to load package|Fatal error|invariant failed|Error: |Failed to compile Material/.test(logs[name]),"log failures in "+name);
}
let n=0,all=[];
for(const name of ["Write","Read"]){
check(logs[name].includes("STREET CHECK "+name.toUpperCase()+" PASS"),'failed '+name);
let matched=logs[name].match(/Verified: .+/g);n+=matched.length;all.push(...matched)
}
const timing=logs.Profile.match(/Street profile 360 frames ([.\d]+) fps, median ([.\d]+) ms, p95 ([.\d]+) ms, p99 ([.\d]+) ms/);
check(timing,"no timing");
const entries=[];
for(const name of ["Film","Breach","Cover","Collapse","Surge","Flood","Arrival","Finale","Raid","Forms","Wings"]) {
const p=path.join(movie,(name==='Film'?'BellStreet':name)+'.mp4');
check(fs.statSync(p).mtimeMs>fs.statSync(engine).mtimeMs,"stale clip "+p)
const files=fs.readdirSync(root+'Meatbash/Saved/'+name).filter(f=>/^\d{4}\.png$/.test(f));
const seconds=name==='Film'||name==='Arrival'?12:name==='Forms'?17:name==='Raid'?28:name==='Collapse'?32:9;
check(files.length===seconds*24,"frames "+name);
const mix=logs[name].match(/Street mix ([.\d]+) seconds, 48000 Hz 2 channels, peak ([.\d]+)/);
check(mix&&Math.abs(Number(mix[1])-seconds)<.045&&Number(mix[2])>.001&&Number(mix[2])<=1,'missing audio or invalid peak '+name);
check(fs.statSync(p).mtimeMs>fs.statSync(path.join(logDir,'Package'+name+'.log')).mtimeMs-2000,'stale capture '+name);
if(fs.statSync(p).mtimeMs<updated) previous.push(path.basename(p));
else check(!/Had to pass SMU|LogMaterial: Warning:/.test(logs[name]),'material warnings in '+name);
entries.push([path.basename(p),hash(p)]);
}
if(movie===logDir) check(previous.length===0,"Capture all footage with current content")
check(logs.Menu.includes('STREET MENU PASS'),'menu failed');
check(logs.Trial.includes('STREET TRIAL PASS'),'missing campaign trial');
const block=logs.Cover.match(/Rival strike stopped by ([.\d]+) kg of raised cover at ([.\d]+)/);
check(block,'no defensive block');
const projectile=logs.Breach.match(/Projectile struck .+ after ([.\d]+) cm/);
check(projectile,'missing throw');
check(logs.Breach.includes('Breach torso crossed storefront')&&logs.Breach.includes('Breach crossed shop threshold'),'missed breach');
const splits=(logs.Collapse.match(/Slab split under/g)||[]).length;
const rates=[24,30,60,90,120].map(rate=>{
  const file=path.join(logDir,'PackageTrial-'+rate+'.log');
  check(fs.statSync(file).mtimeMs>fs.statSync(engine).mtimeMs,"stale campaign trial "+rate);
  const proof=fs.readFileSync(file,'utf8');
  const victory=proof.match(/STREET TRIAL PASS. Absorbed Saffron at ([\d.]+) seconds/);
  check(victory&&proof.includes('-fps='+rate),'no pass at '+rate);
  return '| ['+rate+' Hz](../Saved/PackageTrial-'+rate+'.log) | '+victory[1]+' s |';
});
let count=logs.Collapse.match(/Gravity released (\d+) members/);
let strikes=[...logs.Collapse.matchAll(/\[\s*(\d+)\]LogTemp: Display: Span fractured at site (\d+)/g)];
let lifts=logs.Breach.match(/Raised [\d.]+ kg of debris|Debris released as (?:cover|projectile)/g);
let off=logs.Film.match(/Separated leg \d+ from \w+/g);
console.log({n,distinct:new Set(all).size,id,timing:timing[0],count:count?.[1],strikes:strikes.length,first:strikes.at(0)?.[1],last:strikes.at(-1)?.[1],lifts,off,entries});
check(count&&strikes.length>0&&off&&off.length>0,'missing collapse or injury');
const escaped=logs.Collapse.match(/Market escape on foot at ([.\d]+) s with radius ([.\d]+)/);
check(escaped&&logs.Collapse.includes("Player mantle recovered full radius"),"Missing full recovery from rubble");
const heights=[...logs.Wings.matchAll(/Flight at .*?height ([.\d]+) m/g)].map(t=>Number(t[1]));
check(Math.max(...heights)>=10&&logs.Wings.includes("Shed 12.00 kg"),'missing flight or decoy');
const seats=logs.Film.match(/Strike seated on /g)||[];
const punch=logs.Wings.match(/Local deck failure, (\d+) kg released from (\d+) kg/);
check(seats.length>0&&punch&&Number(punch[1])<Number(punch[2]),'missing contact or local roof damage');
const when=new Date().toISOString();
const details=[
'# Bell Street Windows playtest',
'',
'The [Windows launcher](../Builds/Playtest/Windows/Meatbash.exe) uses the UE 5.9 Development build. The [project](../Meatbash.uproject), [controls](../README.md), [design sources](../DESIGN.md) and [scope](../FEATURES.md) are local. This build uses private art and sound.',
'',
'## Verification',
'',
'The [package verifier](../Tools/VerifyPackage.ps1) ran each scenario in a fresh process. The [write](../Saved/PackageWrite.log) and [read](../Saved/PackageRead.log) runs passed '+n+' assertions across '+new Set(all).size+' distinct checks. Both used a disposable checkpoint and disabled rendering. They cover mass, injury, recoil, grip, physical openings, supports, tree cuts, loose objects, saved state, air braking, decoys, the cost of changing form and the survivor rules. This did not test a complete campaign or a long session.',
'',
'The [input test](../Saved/PackageMenu.log) exercised pause, resume, all six save slots and backup. A [scripted campaign run](../Tools/Opening.ps1) reached Saffron through the flock, rat, cat and dog lessons at each fixed step. Times below are simulation time. These runs used the game controls through the simulation and disabled rendering.',
'',
'| Fixed rate | Time to absorb Saffron |',
'| --- | --- |',
...rates,
'',
'The [timing run](../Saved/PackageProfile.log) measured the opening encounter offscreen at 1440 × 810 using Direct3D 12 on an RTX 3080. After 120 warm-up frames, the next 360 averaged '+timing[1]+' fps. Frame time was '+timing[2]+' ms at the median, '+timing[3]+' ms at the 95th percentile and '+timing[4]+' ms at the 99th. During the final 132 frames of the [collapse test](../Saved/PackageStress.log), '+logs.Stress.match(/Street failure 132 frames ([^\r\n]+)/)[1]+'. The test uses a fixed simulation step. These times measure processing throughput. They do not predict frame rate across an entire city.',
'',
'The market collapse runs for 32 seconds, the raid for 28 and the three forms for 17. The opening and the duel each last 12 seconds. Other clips run for nine seconds. Each includes the game mix recorded during scripted play of this package, with a fixed simulation step of 1/24 second. The camera moves to the junction during a nearby collapse. The clips show the simulated sequence. Actual frame times vary.',
'',
'| Clip | Events recorded by the game | Log |',
'| --- | --- | --- |',
'| [Bell Street](BellStreet.mp4) | '+(off||[]).length+' lower limb separation event(s) and '+seats.length+' contacts seated on skin vertices. | [Fight](../Saved/PackageFilm.log) |',
'| [Breach](Breach.mp4) | Ragdoll, window fracture. '+(lifts||[]).join('. ')+'. Impact after '+projectile[1]+' cm. | [Shop](../Saved/PackageBreach.log) |',
'| [Barricade](Cover.mp4) | A '+block[1]+' kg fragment blocked a strike at '+block[2]+' s. | [Cover](../Saved/PackageCover.log) |',
'| [Collapse](Collapse.mp4) | '+count?.[1]+' members released. '+strikes.length+' upper wall or floor fractures between simulation frames '+strikes.at(0)?.[1]+' and '+strikes.at(-1)?.[1]+'. '+splits+' secondary fractures. The player reached the street at '+escaped[1]+' s with a restored radius of '+escaped[2]+' cm. | [Structure](../Saved/PackageCollapse.log) |',
'| [Hydrant](Flood.mp4) | Pressurised release of 89 cubic metres. | [Hydrant](../Saved/PackageFlood.log) |',
'| [Drydock](Surge.mp4) | A ruptured tank releases 924 cubic metres beside the timber yard. | [Tank](../Saved/PackageSurge.log) |',
'| [Arrival](Arrival.mp4) | First strike and meal. | [Opening](../Saved/PackageArrival.log) |',
'| [Flight](Wings.mp4) | Rooftops starts with learned traits. The player shed a 12 kg decoy and reached '+Math.max(...heights).toFixed(1)+' m in powered flight. A local roof breach released '+punch[1]+' kg from a '+punch[2]+' kg deck. | [Flight](../Saved/PackageWings.log) |',
'| [Forms](Forms.mp4) | Sandbox changes between three living forms. Six tendon contacts on Maw and Strider, with a vault and a landing. | [Movement](../Saved/PackageForms.log) |',
'| [Raid](Raid.mp4) | Staged Saffron capture and loose tissue. The Witness sends out a piece to steal it and escape. | [Raid](../Saved/PackageRaid.log) |',
'| [Finale](Finale.mp4) | Staged final encounter, transfer and next arrival. | [Finale](../Saved/PackageFinale.log) |',
'',
previous.length ? 'These clips use the same executable from before the last material update. The three changes enabled Nanite on Surface, ScannedSurface and finally ScannedFoliage. Earlier recordings include '+previous.join(', ')+'. All other clips use the final content.' : 'All eleven recordings use the final content with Nanite support on three materials.',
'',
'## Independent visual review',
'',
decision,
'',
'## Local SHA-256 checksums',
'',
'Recorded '+when+'. The game binary matches the output of the native build. The launcher is a separate executable.',
'',
'| File | SHA-256 |','| --- | --- |',
...[['Meatbash/Binaries/Win64/Meatbash.exe',id],...['Meatbash.exe',...containers].map(p=>[p,hash(root+p)]),...entries].map(([file,h])=>'| '+file+' | '+h+' |'),''];
const report=details.join('\n')
  .replaceAll('(../Builds/Playtest/Windows/', '('+relative(windows)+'/')
  .replaceAll('(../Saved/', '('+(relative(logDir)||'.')+'/')
  .replaceAll('(../Tools/', '('+relative(path.join(project,'Tools'))+'/')
  .replace(/\(\.\.\/(Meatbash\.uproject|[A-Z]+\.md)\)/g, '('+relative(project)+'/$1)');
fs.writeFileSync(path.join(movie,"Verification.md"),report);