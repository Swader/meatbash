import {cabin} from './CoachInterior.mjs';

// Round the long stamped panels before the game makes breakable windows.
// Positions are metres. Share the curvature field, never the atlas UVs.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const add=(a,b,s=1)=>[a[0]+b[0]*s,a[1]+b[1]*s,a[2]+b[2]*s];
const cross=([x,y,z],[u,v,w])=>[y*w-z*v,z*u-x*w,x*v-y*u];
const unit=(a,normal)=>{const r=Math.sqrt(dot(a,a));return r>1e-8?a.map(x=>x/r):normal};
const key=p=>p.slice(0,3).map(x=>Math.round(x*10000)).join('/');
const sat=x=>Math.max(0,Math.min(x,1));
const smooth=x=>sat(x)**2*(3-2*sat(x));

function normals(groups) {
  const sums=new Map();
  for(const {v,index} of groups) {
    for(let i=0;i<index.length;i+=3) {
      const t=[v[index[i]],v[index[i+1]],v[index[i+2]]];
      const n=unit(cross(sub(t[1],t[0]),sub(t[2],t[0])));
      if(!n) continue;
      const d=dot(n,t[0].slice(3,6))<0?-1:1;
      for(let j=0;j<3;j++) {
        const p=t[j], a=unit(sub(t[(j+1)%3],p)), b=unit(sub(t[(j+2)%3],p));
        if(!a||!b) continue;
        const id=key(p), angle=Math.acos(Math.max(-1,Math.min(1,dot(a,b))));
        sums.set(id,add(sums.get(id)??[0,0,0],n,angle*d));
      }
    }
  }
  for(const [k,n] of sums) sums.set(k,unit(n));
  return sums;
}

function refine(g,field,hood=false) {
  const {v,index}=g, split=new Map();
  function half(i,j) {
    const code=i<j?i+'/'+j:j+'/'+i;
    if(split.has(code)) return split.get(code);
    const a=v[i],b=v[j],d=sub(b,a);
    const length=Math.sqrt(dot(d,d));
    if(hood) {
      // Keep short chords on the hood so its reflected skyline bends
      // continuously across the two shoulders. Split both adjoining faces.
      const bonnet=Math.max(a[0],b[0])>=.87&&Math.max(a[2],b[2])>=.73;
      const roof=Math.max(a[2],b[2])>1.07;
      if(length<.054||(!bonnet&&!roof)) return -1;
    } else if(length<.084) return -1;
    const p=a.map((x,k)=>(x+b[k])*.5);
    const n=field.get(key(a)),m=field.get(key(b));
    // Midpoint of a cubic Hermite edge. Clamp long spans across the
    // windscreen so that the gasket and outer sheet still meet.
    if(n&&m&&dot(n,m)>.2) {
      const bump=sub(m.map(x=>x*dot(d,m)),n.map(x=>x*dot(d,n)));
      const step=Math.min(.101,.021/(Math.sqrt(dot(bump,bump))+1e-9));
      for(let k=0;k<3;k++) p[k]+=bump[k]*step;
    }
    const normal=unit(p.slice(3,6),a.slice(3,6));
    p.splice(3,3,...normal);
    split.set(code,v.length);
    return v.push(p)-1;
  }
  const out=[];
  for(let i=0;i<index.length;i+=3) {
    const a=index[i],b=index[i+1],c=index[i+2],x=half(a,b),y=half(b,c),z=half(c,a);
    // Rotate the winding until an unsplit edge is last.
    if(x>=0&&y>=0&&z>=0) out.push(a,x,z,x,b,y,z,y,c,x,y,z);
    else if(x<0&&y<0&&z<0) out.push(a,b,c);
    else {
      const t=[a,b,c],h=[x,y,z];
      while(h[0]<0||h[2]>=0) {h.push(h.shift());t.push(t.shift());}
      const [u,v,w]=t,[l,r]=h;
      out.push(u,l,w);
      if(r<0) out.push(l,v,w);
      else out.push(l,v,r,l,r,w);
    }
  }
  g.index=out;
}

function stamp(id,p) {
  // Shape the hood crown, rolled shoulders and two pressed stiffening
  // ribs. All sections, including trim, use the same continuous mapping.
  const [x,y,z]=p,w=Math.abs(y);
  const cab=id==='cab',bus=id==='coach';
  const hood=cab?[.79,2.29,.94,.96]:bus?[3.48,4.84,1.29,1.63]:[1.68,2.48,1.11,1.54];
  const [start,end,width,high]=hood, s=(x-start)/(end-start);
  const panel=smooth(s*6)*smooth((1-s)*4.5)*smooth((z-high+.25)/.17)*smooth((width-w)/.18);
  const ribs=Math.exp(-(((w-width*(.67-.12*s))/.051)**2));
  if(cab) {
    // Smooth roll from cowl to radiator instead of two planes meeting
    // above the headlights. Leave the chrome grille below the fold.
    const inset=smooth((x-.8)/.17)*smooth((.927-w)/.132)*smooth((z-.73)/.067);
    const ramp=.068*Math.log1p(Math.exp((x-1.947)/.068));
    const crown=.966-.071*(x-.85)+.038*Math.sin(Math.PI*sat(s))-.336*ramp;
    // The centre press swells between the cowl and grille. A shallow
    // valley separates it from each wheel arch. Die lines converge
    // toward the badge and run out before the hood's folded edge.
    const span=Math.sin(Math.PI*sat((x-.89)/1.31));
    const dish=Math.exp(-(((w-.635+.079*s)/.085)**2));
    const roll=smooth((.594-.172*s-w)/.229);
    const top=crown-.045*(w/.893)**2+.027*ribs*panel+
      span*(.042*roll-.018*dish+.024*(1-(w/.91)**2));
    p[2]+=inset*(top-z);
  } else if(bus) {
    // The engine cover rises above two separate pressed wheel arches.
    // Carry the rollover down the sides, leaving the radiator position
    // and bumper mounts unchanged at full droop.
    const nose=smooth((x-3.32)/.34), lip=smooth((4.86-x)/.21);
    const top=smooth((z-1.11)/.45), edge=.84-.19*sat(s);
    const centre=smooth((edge-w+.035)/.143);
    const ditch=Math.exp(-(((w-edge)/.053)**2));
    const bead=Math.exp(-(((w-.62+.173*s)/.046)**2));
    const arch=Math.exp(-(((w-1.013)/.223)**2));
    const roll=smooth((w-1.038)/.27);
    p[2]+=top*nose*(.14*centre*lip+.046*arch-.036*ditch+.033*bead*lip-.129*roll);
    p[1]+=Math.sign(y)*nose*smooth((z-.86)/.34)*roll*(.053-.082*top);
    // Recess the two windshield panes. The cowl and destination
    // header wrap the outer posts instead of meeting at a right angle.
    const pillar=smooth((x-2.85)/.43)*smooth((3.72-x)/.267);
    const glass=smooth((z-1.60)/.153)*smooth((2.61-z)/.11)*smooth((1.236-w)/.12);
    const rake=smooth((z-1.54)/1.31);
    p[0]+=pillar*(.061*(1-(w/1.26)**2)-.119*rake-.041*glass);
    p[2]-=smooth((z-2.62)/.36)*(.103*smooth((w-.87)/.38)+.079*smooth((x-2.91)/.47));
  } else p[2]+=panel*(.014*ribs+.031*(1-(w/width)**2));
  const shoulder=smooth((w/width-.41)/.59)*smooth((Math.abs(x)-end+.49)/.49);
  p[0]-=Math.sign(x)*shoulder*(cab?.093:.136);
  p[1]-=Math.sign(y)*shoulder*.048;
  const roof=cab?1.41:bus?2.97:2.32;
  p[2]+=smooth((z-roof+.28)/.28)*.037*(1-(w/width)**2);
  if(cab) {
    // Roll the header and cantrail down into the posts. Keep the lamp
    // mounting flat. A common mapping maintains the glass/frame weld.
    const cap=smooth((z-1.11)/.29);
    const bow=1-sat(w/.88)**2;
    const wind=smooth((x-.19)/.245)*smooth((.885-x)/.19);
    const header=Math.exp(-(((x-.358)/.123)**2));
    p[2]+=wind*bow*.049-.036*cap*header-.049*cap*smooth((w-.46)/.383);
    p[2]-=.025*cap*smooth((-.361-x)/.467);
  }
}

// The rear and side photographs use different scales. Register the
// bumper, chrome, lens and trunk seal to the same heights on both sides.
// Cut the stamped panel at each fold so the lens stands proud and its
// rolled trim follows the shell when the quarter panel crumples.
function rearLamps(g) {
  const {v}=g;
  // metres, side atlas row, rear atlas row, relief in mm
  const rows=[
    [.207,438,1271,0],[.318,406,1198,0],[.389,370,1152,4],
    [.42,354,1130,8],[.45,339,1110,6],[.478,326,1092,0],
    [.489,320,1084,-3],[.501,313,1076,4],[.521,303,1063,8],
    [.529,299,1057,2],[.54,294,1050,5],[.57,281,1030,11],
    [.626,262,993,13],[.668,251,965,8],[.681,247,957,3],
    [.689,245,951,-2],[.697,244,946,1],[.716,243,934,0],[.76,241,906,0]
  ];
  const coverage=p=>smooth((-1.79-p[0])/.24)*smooth((Math.abs(p[1])-.265)/.123);
  for(const [z] of rows) {
    const next=[],edge=new Map();
    function cut(a,b) {
      if(v[a][2]===z)return a;
      if(v[b][2]===z)return b;
      const id=a<b?a+'/'+b:b+'/'+a;
      if(!edge.has(id)) {
        const f=(z-v[a][2])/(v[b][2]-v[a][2]);
        const p=v[a].map((x,i)=>x+f*(v[b][i]-x));
        p[2]=z;
        edge.set(id,v.push(p)-1);
      }
      return edge.get(id);
    }
    for(let i=0;i<g.index.length;i+=3) {
      const t=g.index.slice(i,i+3);
      if(!t.some(k=>coverage(v[k])>0)||!t.some(k=>v[k][2]<z)||!t.some(k=>v[k][2]>z)) {
        next.push(...t);
        continue;
      }
      for(const sign of [-1,1]) {
        const poly=[];
        for(let j=0;j<3;j++) {
          const a=t[j],b=t[(j+1)%3],sa=(v[a][2]-z)*sign,sb=(v[b][2]-z)*sign;
          if(sa>=0)poly.push(a);
          if(sa*sb<0)poly.push(cut(a,b));
        }
        for(let j=2;j<poly.length;j++)next.push(poly[0],poly[j-1],poly[j]);
      }
    }
    g.index=next;
  }
  const joins=new Map();
  for(const p of v) {
    const [x,y,z]=p,w=Math.abs(y),side=p[7]<.5;
    const gain=coverage(p);
    if(!gain||z<.207||z>.94)continue;
    const i=rows.findIndex(r=>r[0]>=z);
    const a=rows[i<0?rows.length-1:Math.max(i-1,0)],b=rows[i<0?rows.length-1:i];
    const f=a===b?0:(z-a[0])/(b[0]-a[0]);
    const sample=j=>a[j]+(b[j]-a[j])*f;
    const trim=gain*(1-smooth((z-.76)/.05));
    const u=p[6]*1536;
    if(side) {
      // Turn the marker onto the quarter panel without pulling any
      // grey photographic backdrop over the rounded tip of the trunk.
      const border=54+39*smooth((z-.671)/.029);
      p[6]=(u+(border-38)*sat((117-u)/79)*trim)/1536;
    } else {
      const inset=18+15*smooth((z-.666)/.073);
      p[6]=(u-Math.sign(y)*inset*trim*smooth((w-.65)/.18))/1536;
    }
    p[7]+=(sample(side?1:2)/1280-p[7])*trim;
    // The top of the marker is well below the belt line. Project the
    // stripe horizontally on the rounded shoulder or it dips over the
    // lamp and picks up part of the grey backdrop near the trunk lid.
    if(side&&z>.668) {
      const t=gain*smooth((z-.668)/.029)*(1-smooth((z-.886)/.054));
      const s=96+(x+2.119)*126;
      p[6]+=(s/1536-p[6])*t;
      p[7]+=((249+400*(.8-z))/1280-p[7])*t;
    }
    // Drive displacement from position. The split normals and UVs at
    // the seam cannot be used to offset the two halves independently.
    const wrap=smooth((x+2.25)/.234);
    const lift=sample(3)*.001*gain;
    const original=key(p);
    p[0]-=lift*Math.cos(wrap*1.36);
    p[1]+=lift*Math.sign(y)*Math.sin(wrap*1.36);
    if(i>0&&z===b[0]&&Math.abs(x+2.119)<.012&&w>.8) {
      const other=joins.get(original);
      if(other&&other.side!==side&&Math.hypot(...sub(p,other.p))>.0002)throw Error('Split rear lens');
      joins.set(original,{p,side});
    }
  }
  if(joins.size<22)throw Error('Rear light seam not found on both corners');
}

function roofSign() {
  // Raised black lettering on the two illuminated faces. This is a
  // separate paint section of the same cage, including after a roof dent.
  const strokes=[
    [[0,0,1,0],[.5,0,.5,1]],
    [[0,1,.47,0],[.52,0,1,1],[.21,.61,.79,.61]],
    [[0,0,1,1],[0,1,1,0]],
    [[.5,0,.5,1],[.08,0,.92,0],[.08,1,.92,1]]
  ];
  const v=[],tri=[];
  for(const s of [-1,1]) for(const [i,glyph] of strokes.entries()) {
    for(const [a,b,c,d] of glyph) {
      const o=v.length, h=.0063/Math.hypot(d-b,c-a);
      for(const [u,w,k] of [[a,b,1],[c,d,1],[c,d,-1],[a,b,-1]])
        v.push([s>0?.134:-.046,s*((1.5-i)*.076+(.5-u)*.052+h*k*(d-b)),1.567-w*.049-h*k*(c-a),s,0,0,u,w]);
      tri.push(o,o+1,o+2,o,o+2,o+3);
    }
  }
  const bytes=Buffer.alloc(12+40*v.length+4*tri.length);
  [10,v.length,tri.length].forEach((a,i)=>bytes.writeInt32LE(a,i*4));
  v.forEach((p,i)=>p.forEach((f,j)=>bytes.writeFloatLE(f,12+40*i+j*4)));
  tri.forEach((t,i)=>bytes.writeInt32LE(t,12+40*v.length+i*4));
  return bytes;
}

// The old closed car has a continuous painted deck from bonnet to
// boot. Keep both ends and the rolled sill. Trim the intervening
// triangles at the actual cabin aperture before fitting the lining.
function openCabin({v,index},bus=false) {
  const opening=bus?[[0,1,-4.41],[0,-1,-3.39],[1,1,-1.23],[1,-1,-1.23]]:[[0,1,-1.179],[0,-1,-.815],[1,1,-.908],[1,-1,-.908]];
  const out=[];
  let removed=0;
  function emit(loop) {
    for(let i=2;i<loop.length;i++) {
      const [a,b,c]=[loop[0],loop[i-1],loop[i]];
      const n=cross(sub(v[b],v[a]),sub(v[c],v[a]));
      if(dot(n,n)>1e-20)out.push(a,b,c);
    }
  }
  for(let j=0;j<index.length;j+=3) {
    let patch=index.slice(j,j+3);
    const deck=patch.every(i=>v[i][2]>(bus?1.49:.85)&&v[i][2]<(bus?1.83:1.07)&&v[i][5]>.7);
    if(!deck||opening.some(([k,s,d])=>patch.every(i=>s*v[i][k]<=d))) {
      out.push(...patch);
      continue;
    }
    for(const [k,s,d] of opening) {
      const keep=[],inside=[];
      for(let q=0;q<patch.length;q++) {
        const a=patch[q],b=patch[(q+1)%patch.length];
        const l=s*v[a][k]-d,r=s*v[b][k]-d;
        if(l<=0)keep.push(a);
        if(l>=0)inside.push(a);
        if(l*r>=0)continue;
        const t=l/(l-r);
        const point=v[a].map((x,i)=>x+t*(v[b][i]-x));
        point.splice(3,3,...unit(point.slice(3,6)));
        const edge=v.push(point)-1;
        keep.push(edge);inside.push(edge);
      }
      emit(keep);
      patch=inside;
      if(patch.length<3)break;
    }
    if(patch.length>=3) removed++;
  }
  if(!removed)throw Error('Missing solid deck under vehicle roof');
  index.length=0;
  for(const p of out)index.push(p);
}

// The donor's B-post is vertical. The rolled door skin leans in by
// 14 cm. Fit its rubber surround to the same curved sheet as the glass.
function fitDoorPosts(sections,{v,index}) {
  const panel=(side,z)=>{
    const x=-.0875;
    let reach=-Infinity;
    for(let i=0;i<index.length;i+=3) {
      const a=v[index[i]],b=v[index[i+1]],c=v[index[i+2]];
      if(Math.min(a[0],b[0],c[0])>x||Math.max(a[0],b[0],c[0])<x) continue;
      const p=sub(b,a),q=sub(c,a),d=p[0]*q[2]-q[0]*p[2];
      if(Math.abs(d)<1e-10)continue;
      const s=((x-a[0])*q[2]-(z-a[2])*q[0])/d;
      const t=((z-a[2])*p[0]-(x-a[0])*p[2])/d;
      if(s>=-1e-6&&t>=-1e-6&&s+t<1.000001)reach=Math.max(reach,side*(a[1]+p[1]*s+q[1]*t));
    }
    if(reach<.73||reach>.99)throw Error('Missing door glass at '+z);
    return reach;
  };
  const id=sections.findIndex(s=>s.readInt32LE(0)===3);
  const seal=sections[id]=Buffer.from(sections[id]);
  const fitted=new Map();
  for(let i=0;i<seal.readUInt32LE(4);i++) {
    const o=12+40*i;
    const [x,y,z,nx,ny,nz]=Array.from({length:6},(_,j)=>seal.readFloatLE(o+4*j));
    if(Math.abs(x+.0875)>.011||Math.abs(Math.abs(y)-.896)>.021||z<.99)continue;
    const side=Math.sign(y);
    let ends=fitted.get(side);
    if(!ends) {
      const bottom=panel(side,.999),upper=panel(side,1.343);
      ends={bottom,slope:(upper-bottom)/.344};
      fitted.set(side,ends);
      for(const mid of [1.08,1.17,1.26])
        if(Math.abs(panel(side,mid)-bottom-(mid-.999)*ends.slope)>.008)throw Error('B-post lost contact');
    }
    const {bottom,slope}=ends;
    const yy=side*(bottom+(z-.999)*slope+.003+(Math.abs(y)-.896)*.72);
    const n=unit([nx/2.6,ny/.72,nz-ny*side*slope/.72]);
    [-.0875+(x+.0875)*2.6,yy,z,...n].forEach((f,j)=>seal.writeFloatLE(f,o+j*4));
  }
  if(fitted.size!==2)throw Error('Missing door post');
}

export function roundPanels(id,sections) {
  const groups=[];
  for(let s=0;s<sections.length;s++) {
    const b=sections[s],mat=b.readUInt32LE(0),n=b.readUInt32LE(4),m=b.readUInt32LE(8);
    if(![2,4,6,7,8,9].includes(mat)) continue;
    const v=Array.from({length:n},(_,i)=>Array.from({length:8},(_,j)=>b.readFloatLE(12+40*i+4*j)));
    if(v.every(p=>p[2]<1)) continue; // tyre sidewalls
    const index=Array.from({length:m},(_,i)=>b.readUInt32LE(12+40*n+4*i));
    // The front and rear photos include seats, wipers and a grey
    // backdrop. Sample the unobstructed tint on the side window instead.
    // The actual seats and blades are modelled in cabin(). UV1 still
    // follows the physical pane for moving rain.
    if(id==='cab'&&mat===2) for(const p of v) {
      if(p[7]>.42&&p[2]>.85) {
        p[6]=.403+p[1]*.031;
        p[7]=.051+(1.38-p[2])*.133;
      }
    }
    groups.push({s,mat,v,index});
  }
  if(groups.length!==2) throw Error('Expected two painted shell sections on '+id);
  for(let pass=0;pass<(id==='van'?2:3);pass++) {
    const field=normals(groups);
    for(const g of groups) refine(g,field,pass===2);
  }
  for(const {v} of groups) for(const p of v) stamp(id,p);
  if(id==='cab') {
    rearLamps(groups.find(g=>g.mat===2));
    openCabin(groups.find(g=>g.mat===4));
  }
  if(id==='coach') {
    // At the rear lip the original side UVs landed on (505,372),
    // exposing the photographed tyre beside the moving wheel.
    // Place the chrome at (438,321) and keep both tyres off the paint.
    for(const p of groups.find(g=>g.mat===6).v) {
      const u=p[6]*1536,v=p[7]*1280;
      if(v<=244||v>=500) continue;
      // Register the rear cutout to the photograph. Preserve the two
      // separate UV islands that keep the lettering readable on both sides.
      const x=u<418?38+(u-38)*304/380
             :u<592?342+(u-418)*192/174
             :u<615?534+(u-592)*81/23
             :u+11*sat((u-1258)/30)*sat((1495-u)/45);
      const lip=sat((83-Math.abs(u-505))/26);
      const arch=-51*smooth((v-285)/86)+38*sat((v-372)/116);
      const skirt=44*sat((370-x)/340)*sat((v-364)/122);
      p[6]+=(x-u)*smooth((v-244)/10)/1536;
      p[7]+=(lip*arch-skirt)/1280;
    }
    // The original trim had constant UVs. Supply a continuous paint
    // coordinate and open the solid deck beneath the windshield.
    const shell=groups.find(g=>g.mat===7);
    for(const p of shell.v) {
      p[6]=p[0]*.624+p[2]*.214;
      p[7]=p[1]*.624+p[2]*.087;
    }
    openCabin(shell,true);
  }
  const field=normals(groups);
  const result=sections.slice();
  for(const {s,mat,v,index} of groups) {
    const n=v.length, m=index.length;
    const b=Buffer.alloc(12+40*n+4*m);
    [mat,n,m].forEach((a,i)=>b.writeUInt32LE(a,i*4));
    for(let i=0;i<n;i++) {
      const p=v[i],original=p.slice(3,6),mean=field.get(key(p));
      if(mean&&dot(mean,original)>.45) p.splice(3,3,...unit(add(mean,original,.087),original));
      if(!p.every(Number.isFinite)) throw Error('Nonfinite coordinate on '+id);
      p.forEach((f,j)=>b.writeFloatLE(f,12+40*i+4*j));
    }
    index.forEach((k,i)=>b.writeUInt32LE(k,12+40*n+4*i));
    result[s]=b;
  }
  if(id==='cab') {
    fitDoorPosts(result,groups.find(g=>g.mat===2));
    const lamp=sections.findIndex(s=>s.readInt32LE(0)===5);
    const lens=result[lamp]=Buffer.from(sections[lamp]);
    for(let i=0;i<lens.readInt32LE(4);i++) {
      const offset=12+40*i+8;
      lens.writeFloatLE(lens.readFloatLE(offset)+.037,offset);
    }
    result.push(roofSign());
  }
  result.push(...cabin(id,groups));
  return result;
}
