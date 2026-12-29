// Convert the three private animal scans to the existing skinned scan format.
// Run one at a time to keep only one high-resolution geometry buffer live.
import fs from 'node:fs';
import {execFileSync} from 'node:child_process';
import {MeshoptSimplifier as simplify} from '../Saved/Bake/package/meshopt_simplifier.module.js';
await simplify.ready;
const [, , name, ffmpeg]=process.argv;
const slug=name.toLowerCase();
const cfg={
  Rat:{yaw:0,triangles:16000},
  Cat:{yaw:Math.PI/2,triangles:19700},
  Dog:{yaw:0,triangles:24500}
}[name];
if(!cfg) throw Error('Expected Rat, Cat or Dog');
const b=fs.readFileSync('SourceArt/'+name+'.glb');
const end=20+b.readUInt32LE(12),g=JSON.parse(b.toString('utf8',20,end));
if(g.meshes.length!==1||g.meshes[0].primitives.length!==1||g.nodes.some(n=>n.matrix||n.rotation||n.scale)) throw Error('Inspect GLB transforms before import');
const prim=g.meshes[0].primitives[0],attrs=prim.attributes;
function attr(i,size,kind=5126) {
  const a=g.accessors[i],v=g.bufferViews[a.bufferView];
  if(a.componentType!==kind||v.byteStride&&v.byteStride!==size*4) throw Error('Unexpected mesh format');
  const T=kind===5126?Float32Array:Uint32Array;
  return new T(b.buffer,b.byteOffset+end+8+(v.byteOffset||0)+(a.byteOffset||0),a.count*size);
}
const p=attr(attrs.POSITION,3),n=attr(attrs.NORMAL,3),uv=attr(attrs.TEXCOORD_0,2);
const tri=attr(prim.indices,1,5125);
let {min,max}=g.accessors[attrs.POSITION];
console.log(name,min,max,'source triangles',tri.length/3);
const size=max[1]-min[1];
const cos=Math.cos(cfg.yaw),sin=Math.sin(cfg.yaw);
function point(i) {
    const x=(p[3*i+2]-(max[2]+min[2])/2)/size;
    const y=(p[3*i]-(max[0]+min[0])/2)/size;
    return [cos*x+sin*y,cos*y-sin*x,(p[3*i+1]-min[1])/size];
}
if(ffmpeg==='inspect') {
  for(let axis=0;axis<2;axis++) {
    let a=Array.from({length:18},()=>new Uint32Array(69));
    let range=(max[axis?0:2]-min[axis?0:2])/size;
    for(let i=0;i<p.length/3;i+=11) {
      let v=point(i);
      let r=Math.round(17*(1-v[2]));
      a[r][Math.round(34+68*v[axis]/range)]++;
    }
    console.log(a.map(row=>Array.from(row,v=>v>100?'#':v>19?'o':v>1?'+':' ').join('')).join('\n'));
  }
  process.exit();
}
const [indices,error]=simplify.simplifyWithAttributes(tri,p,3,uv,2,[.13,.13],null,cfg.triangles*3,.072,['Prune']);
const [remap,count]=simplify.compactMesh(indices);
console.log('Reduced',count,indices.length/3,error);
if(indices.length/3>66000||count<2200) throw Error('Inspect reduction');
const out=Buffer.alloc(12+40*count+4*indices.length);
out.writeUInt32LE(count,4);out.writeUInt32LE(indices.length,8);
const vertices=Array(count);
for(let i=0;i<remap.length;i++) if(remap[i]<count) vertices[remap[i]]=i;
const paws=vertices.map(point).filter(v=>v[2]<.098&&(name!=='Rat'||v[0]>-.27));
let lo=Math.min(...paws.map(p=>p[0])),hi=Math.max(...paws.map(p=>p[0]));
const centre=(hi+lo)/2;
const offset=(Math.min(...paws.map(p=>p[1]))+Math.max(...paws.map(p=>p[1])))*.5;
console.log('Paws',lo,hi,centre);
const sat=x=>Math.min(1,Math.max(0,x));
const contacts=[0,0,0,0];
vertices.forEach((v,i)=>{
    const at=i*40+12;
    let [x,y,z]=point(v);
    x-=centre;y-=offset;
    const nx=n[3*v+2],ny=n[3*v];
    [x,y,z,cos*nx+sin*ny,cos*ny-sin*nx,n[3*v+1],uv[2*v],uv[2*v+1]].forEach((a,j)=>out.writeFloatLE(a,at+j*4));
    let leg=(x<0?2:0)+(y<0?1:0);
    let tail=sat((-x-(hi-lo)/2-.035)*5);
    let head=sat((z-.56)*5)*sat((x-.04)*5);
    let paw=sat((.38-z)*4)*(1-tail),limb=(sat((.59-z)*4)-sat((.38-z)*4))*(1-tail);
    let upper=Math.max(head,tail);
    let ids=[0,1+leg*2,2+leg*2,head>tail?9:10];
    let weights=[0,Math.round(limb*(1-upper)*255),Math.round(paw*(1-upper)*255),Math.round(upper*255)];
    if(z<.13&&weights[2]>150) contacts[leg]++;
    let total=weights.reduce((a,b)=>a+b);
    if(total>255) { weights[1]-=total-255; total=255; }
    weights[0]=255-total;
    Buffer.from([...ids,...weights]).copy(out,at+32);
});
if(contacts.some(v=>v<3)) throw Error('Missing weighted paw '+contacts);
console.log('Contact vertices',contacts);
Buffer.from(indices.buffer,indices.byteOffset,indices.byteLength).copy(out,12+40*count);
fs.writeFileSync('Content/Anatomy/'+slug+'.mesh',out);
const m=g.materials[prim.material],base=m.pbrMetallicRoughness.baseColorTexture;
for(const [id,t] of [[slug,base],[slug+'_n',m.normalTexture],[slug+'_rm',m.pbrMetallicRoughness.metallicRoughnessTexture]]) {
    const view=g.bufferViews[g.images[g.textures[t.index].source].bufferView];
    const start=end+8+view.byteOffset;
    execFileSync(ffmpeg,['-loglevel','error','-threads','1','-y','-i','pipe:0','-frames:v','1','Saved/Bake/'+id+'.png'],{input:b.subarray(start,start+view.byteLength)});
}
