// Extract the original game maps without rerendering a lit preview.
import fs from 'node:fs'
import {execFileSync} from 'node:child_process'
const [, , name, ffmpeg]=process.argv
if(!/^[A-Za-z0-9]+$/.test(name))throw Error('Missing model name')
const bytes=fs.readFileSync('SourceArt/'+name+'.glb')
const end=20+bytes.readUInt32LE(12)
const glb=JSON.parse(bytes.toString('utf8',20,end))
const mat=glb.materials[glb.meshes[0].primitives[0].material]
const pbr=mat.pbrMetallicRoughness
for(const [map,suffix] of [[pbr.baseColorTexture,''],[mat.normalTexture,'_n'],[pbr.metallicRoughnessTexture,'_rm']]){
  const image=glb.images[glb.textures[map.index].source]
  const view=glb.bufferViews[image.bufferView]
  const start=end+8+(view.byteOffset??0)
  execFileSync(ffmpeg,['-loglevel','error','-y','-i','pipe:0','-frames:v','1',
    'Saved/Bake/'+name.toLowerCase()+suffix+'.png'],{input:bytes.subarray(start,start+view.byteLength)})
}

