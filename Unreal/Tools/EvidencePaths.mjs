import fs from 'node:fs'
import path from 'node:path'

export const project=path.resolve(import.meta.dirname,'..')
const build=process.env.MEATBASH_BUILD || 'Playtest'
const session=process.env.MEATBASH_EVIDENCE || ''
if(!/^[A-Za-z0-9_-]+$/.test(build)||!/^[A-Za-z0-9_-]*$/.test(session))
    throw Error('Use directory names for MEATBASH_BUILD and MEATBASH_EVIDENCE')
if((build==='Playtest') !== (session===''))
    throw Error('A different build needs its own evidence directory')
export const windows=path.join(project,'Builds',build,'Windows')
export const movie=path.join(project,'Evidence',session)
export const logDir=session?movie:path.join(project,'Saved')
export const binary=path.join(windows,'Meatbash/Binaries/Win64/Meatbash.exe')
export const relative=file=>path.relative(movie,file).replaceAll('\\','/')
for (const name of [movie,logDir,binary]) if (!fs.existsSync(name)) throw Error('Missing '+name)
