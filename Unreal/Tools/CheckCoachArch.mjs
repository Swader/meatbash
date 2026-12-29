// Check for samples of the two photographed tyres on the stationary
// side paint of the 1536 by 1280 coach atlas. The real wheels are
// separate spinning components and intentionally use their own UVs.
import {readFileSync} from 'node:fs';
const mesh=readFileSync(process.argv[2]??new URL('../Content/Anatomy/coach.mesh',import.meta.url));
const photos=[
  {name:'rear',x:445,y:465,r:74,h:103},
  {name:'front',x:1376,y:495,r:73,h:92},
];
const masks=[new Uint8Array(1536*576),new Uint8Array(1536*576)];
for(let p=0,section=0;p<mesh.length;++section) {
  const mat=mesh.readUInt32LE(p),n=mesh.readUInt32LE(p+4),k=mesh.readUInt32LE(p+8);
  p+=12;
  const start=p,index=start+40*n;
  p=index+4*k;
  if(section<12||mat!==6) continue;
  function point(i) {
    const j=mesh.readUInt32LE(index+4*i);
    if(j>=n) throw Error('Out of bounds panel index');
    const off=start+40*j;
    return [1536*mesh.readFloatLE(off+24),1280*mesh.readFloatLE(off+28),mesh.readFloatLE(off+4)];
  }
  for(let i=0;i<k;i+=3) {
    const [x,y,side]=point(i),b=point(i+1),c=point(i+2);
    const u=b[0]-x,v=b[1]-y,l=c[0]-x,w=c[1]-y,det=u*w-v*l;
    if(Math.abs(det)<1e-10) continue;
    const mask=masks[Number(side>=0)];
    const x0=Math.max(0,Math.floor(Math.min(x,b[0],c[0]))),x1=Math.min(1536,Math.ceil(Math.max(x,b[0],c[0])));
    const y0=Math.max(0,Math.floor(Math.min(y,b[1],c[1]))),y1=Math.min(576,Math.ceil(Math.max(y,b[1],c[1])));
    for(let row=y0;row<y1;++row) for(let col=x0;col<x1;++col) {
      const dx=col+.5-x,dy=row+.5-y;
      const a=(w*dx-l*dy)/det,d=(u*dy-v*dx)/det;
      if(a>=0&&d>=0&&a+d<=1) mask[col+row*1536]=1;
    }
  }
}
for(const [side,mask] of masks.entries()) {
  // A missing painted panel should fail rather than look like zero overlap.
  if(!mask[200+320*1536]||!mask[860+320*1536]) throw Error('Missing coach side paint');
  for(const {name,x,y,r,h} of photos) {
    let sampled=0,total=0;
    for(let v=y-h;v<Math.min(576,y+h);v++) for(let u=x-r;u<x+r;u++) {
      if(((v-y)/h)**2+((u-x)/r)**2>1)continue;
      sampled+=mask[u+1536*v];
      ++total;
    }
    console.log(side?'right':'left',name,sampled,'of',total,'tyre pixels covered by paint');
    if(sampled)process.exitCode=1;
  }
}
