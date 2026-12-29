// Join complete recordings without re-encoding gameplay frames or changing speed.
import fs from 'node:fs'
import path from 'node:path'
import {execFileSync} from 'node:child_process'
import {movie,binary,logDir,relative} from './EvidencePaths.mjs'
const ffmpeg=execFileSync('uv',['run','--with','imageio-ffmpeg','python','-c','import imageio_ffmpeg as f; print(f.get_ffmpeg_exe())'],{encoding:'utf8'}).trim()
const shots=[
 ['Arrival','First meal',12],['BellStreet','Saffron',12],['Breach','Through the storefront',12],
 ['Cover','Barricade',12],['Collapse','Market collapse and escape',32],
 ['Flood','Hydrant'],['Surge','Drydock'],['Forms','Three forms',17],['Wings','Rooftop flight'],
 ['Raid','Witness raid (staged opening)',28],['Finale','Last core (staged encounter)']
]
function run(args) {
  return execFileSync(ffmpeg,['-hide_banner','-xerror','-nostdin','-nostats',...args],{cwd:movie,encoding:'utf8',stdio:['ignore','pipe','pipe']})
}
function check(file,seconds) {
  const name=path.join(movie,file)
  if(fs.statSync(name).mtimeMs<=fs.statSync(binary).mtimeMs) throw Error('Stale '+file)
  const progress=run(['-v','error','-progress','pipe:1','-threads','3','-i',file,'-map','0:v:0','-map','0:a:0','-f','null','-'])
  const frames=Number([...progress.matchAll(/^frame=(\d+)/gm)].at(-1)?.[1])
  const duration=Number([...progress.matchAll(/^out_time_us=(\d+)/gm)].at(-1)?.[1])/1e6
  if(!progress.includes('progress=end')||frames!==seconds*24||Math.abs(duration-seconds)>.055)
      throw Error('Unexpected media duration for '+file+' '+frames+' frames '+duration+' seconds')
  console.log(file,frames,'frames',duration,'s')
}
const concat=[],meta=[';FFMETADATA1','title=Meatbash • Bell Street | Windows playtest']
const chapters=[]
let t=0
for(const [id,title,length=9] of shots) {
  check(id+'.mp4',length)
  concat.push("file '"+path.relative(logDir,path.join(movie,id+'.mp4')).split(path.sep).join('/')+"'",'duration '+length)
  meta.push('[CHAPTER]','TIMEBASE=1/1000','START='+t*1000,'END='+(t+length)*1000,'title='+title)
  chapters.push('| '+Math.floor(t/60)+':'+String(t%60).padStart(2,'0')+' | ['+title+']('+id+'.mp4) |')
  t+=length
}
fs.writeFileSync(path.join(logDir,'Playlist.txt'),concat.join('\n')+'\n')
fs.writeFileSync(path.join(logDir,'Chapters.txt'),meta.join('\n')+'\n')
run(['-loglevel','error','-y','-f','concat','-safe','0','-i',relative(path.join(logDir,'Playlist.txt')),'-f','ffmetadata','-i',relative(path.join(logDir,'Chapters.txt')),
  '-map','0:v:0','-map','0:a:0','-map_metadata','1','-map_chapters','1','-c:v','copy','-af','aresample=async=1000:first_pts=0','-c:a','aac','-b:a','224k','-movflags','+faststart','Playtest.mp4'])
check('Playtest.mp4',t)
fs.writeFileSync(path.join(movie,'Chapters.md'),['# Meatbash • Bell Street','','[Watch the complete playtest](Playtest.mp4) or open one recording below. It contains graphic fictional violence. Each chapter starts a separate run. All eleven use the Windows executable, scripted controls, real game audio and a fixed step of 1/24 second. The recording speed hides frame drops. See [measurements and checks](Verification.md) for actual frame times and recording details. Open the [comparison player](Compare.html) for the reference footage.','','| Start | Recording |','| --- | --- |',...chapters,''].join('\n'))
