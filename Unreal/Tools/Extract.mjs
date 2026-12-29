// Decode the private Bell Street scans once, outside the game. Preserve scan geometry and skin weights.
import fs from 'node:fs';
import {coachSign} from './Placard.mjs';
import {roundPanels} from './CoachPanels.mjs';
import {join} from 'node:path';
import {execFileSync} from 'node:child_process';
import {MeshoptDecoder} from '../Saved/Bake/package/meshopt_decoder.module.js';
await MeshoptDecoder.ready;
const [, , src, ffmpeg,vehicle] = process.argv;
if(vehicle&&!['cab','coach','van'].includes(vehicle))throw Error('Unknown vehicle');
const out = 'Saved/Bake', dest = 'Content/Anatomy';
fs.mkdirSync(dest,{recursive:true});
function texture(name, bytes) {
  execFileSync(ffmpeg, ['-loglevel','error','-y','-i','pipe:0','-frames:v','1',join(out,name+'.png')],{input:bytes});
}
if(!vehicle)for(const name of ['Brute','Ochre','Maw']) {
  const mesh=fs.readFileSync('SourceArt/'+name+'.glb');
  const end=20+mesh.readUInt32LE(12);
  const g=JSON.parse(mesh.toString('utf8',20,end));
  const rm=g.materials[0].pbrMetallicRoughness.metallicRoughnessTexture.index;
  const view=g.bufferViews[g.images[g.textures[rm].source].bufferView];
  texture(name.toLowerCase()+'_rm',mesh.subarray(end+8+view.byteOffset,end+8+view.byteOffset+view.byteLength));
}
if(!vehicle)for(const name of ['asphalt','asphalt-n','walk','walk-n','brick','brick-n','cement','cement-n','bark','bark-n','bough','muscle','muscle-n','cords','cords-n','cut','cut-n','grit-n','hide','loft','limestone','market','diner','pharmacy','repair','factory','bakery','mural','weather','fascia']) {
  texture(name.replace('-','_'), fs.readFileSync(join(src,name+'.webp')));
}
for (const name of ['walker','porter','clerk','bird','saffron','boulder','morsel','fleet']) {
  if(vehicle&&name!=='fleet')continue;
  const b=fs.readFileSync(join(src,name+'.glb')), end=20+b.readUInt32LE(12);
  const g=JSON.parse(b.toString('utf8',20,end)), bin=b.subarray(end+8);
  const views=g.bufferViews.map(v=>{
    const e=v.extensions?.EXT_meshopt_compression;
    if(!e) return bin.subarray(v.byteOffset||0,(v.byteOffset||0)+v.byteLength);
    const dst=Buffer.alloc(e.count*e.byteStride);
    MeshoptDecoder.decodeGltfBuffer(dst,e.count,e.byteStride,bin.subarray(e.byteOffset||0,(e.byteOffset||0)+e.byteLength),e.mode,e.filter);
    return dst;
  });
  const skins=['cab','coach','van'];
  if(!vehicle)g.textures?.forEach((t,i)=>texture(name==='fleet'?skins[i]:name,views[g.images[t.extensions.EXT_texture_webp.source].bufferView]));
  function array(index) {
    if(index===undefined) return ()=>[];
    const a=g.accessors[index], view=views[a.bufferView], w={VEC2:2,VEC3:3,VEC4:4,SCALAR:1}[a.type];
    const [method,bytes,d]={5126:['readFloatLE',4,1],5120:['readInt8',1,127],5121:['readUInt8',1,255],5122:['readInt16LE',2,32767],5123:['readUInt16LE',2,65535],5125:['readUInt32LE',4,1]}[a.componentType];
    const stride=g.bufferViews[a.bufferView].byteStride||w*bytes;
    return i=>Array.from({length:w},(_,k)=>view[method]((a.byteOffset||0)+i*stride+k*bytes)/(a.normalized?d:1));
  }
  for(const root of g.scenes[0].nodes) {
    const id=name==='fleet'?g.nodes[root].name:name;
    if(vehicle&&id!==vehicle)continue;
    if(id==='wreck' || !g.nodes[root].children && g.nodes[root].mesh===undefined) continue;
    const sections=[];
    function collect(node,offset) {
      const o=g.nodes[node], p=offset.map((x,k)=>x+(o.translation?.[k]||0));
      if(o.rotation || o.scale) throw Error('unexpected scan transform');
      for(const prim of g.meshes[o.mesh]?.primitives||[]) {
        const a=prim.attributes;
        const [pos,norm,uv,joint,weights,tri]=[a.POSITION,a.NORMAL,a.TEXCOORD_0,a.JOINTS_0,a.WEIGHTS_0,prim.indices].map(array);
        const n=g.accessors[a.POSITION].count, m=g.accessors[prim.indices].count;
        const data=Buffer.alloc(12+40*n+4*m);
        data.writeInt32LE(prim.material??0);data.writeInt32LE(n,4);data.writeInt32LE(m,8);
        for(let i=0;i<n;++i) {
          const at=12+40*i;
          const [x,y,z]=pos(i).map((v,k)=>v+p[k]),[nx,ny,nz]=norm(i);
          const v=name==='fleet'?[x,z,y,nx,nz,ny]:[z,x,y,nz,nx,ny];
          [...v,...uv(i)].forEach((f,j)=>data.writeFloatLE(f,at+j*4));
          joint(i).forEach((j,k)=>data[at+32+k]=j);
          weights(i).forEach((v,k)=>data[at+36+k]=Math.round(255*v));
        }
        for(let i=0;i<m;i++) data.writeUInt32LE(tri(i)[0],12+40*n+4*i);
        sections.push(id==='coach'?coachSign(data):data);
      }
      o.children?.forEach(child=>collect(child,p));
    }
    collect(root,[0,0,0]);
    if(sections.length) {
      const output=name==='fleet'?roundPanels(id,sections):sections;
      fs.writeFileSync(join(dest,id+'.mesh'),Buffer.concat(output));
      console.log(id,sections.length);
    }
  }
}
