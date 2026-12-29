// The interior rides the same deformation cage as the outer panels.
// Section normals use the Unreal scan winding. Dimensions are metres.
export function cabin(id,shell) {
  const taxi=id==='cab', bus=id==='coach';
  const panes=new Map();
  const sub=(a,b)=>a.map((x,j)=>x-b[j]);
  const dot=(a,b)=>a.reduce((s,x,j)=>s+x*b[j],0);
  const cross=([x,y,z],[a,b,c])=>[y*c-z*b,z*a-x*c,x*b-y*a];
  function surface(mat,m,n,sample) {
    if(!panes.has(mat)) panes.set(mat,{v:[],tri:[]});
    const {v,tri}=panes.get(mat);
    for(let i=0;i<=m;i++) for(let j=0;j<=n;j++) {
      const [p,d,uv]=sample(i/m,j/n);
      const s=Math.hypot(...d);
      if(!s||!p.every(Number.isFinite)) throw Error('Bad cabin frame');
      const a=v.push([...p,...d.map(x=>x/s),...(uv??[i/m,j/n])])-1;
      if(!i||!j) continue;
      const b=a-1,c=a-1-n,e=c-1;
      const normal=cross(sub(v[b].slice(0,3),p),sub(v[c].slice(0,3),p));
      if(dot(normal,d)>0) tri.push(a,c,b,b,c,e);
      else tri.push(a,b,c,b,e,c);
    }
  }
  function pad(mat,centre,size,round=.38,angle=0) {
    const bend=(x,r)=>Math.sign(x)*Math.abs(x)**r;
    const turn=([x,y,z])=>[x*Math.cos(angle)-z*Math.sin(angle),y,x*Math.sin(angle)+z*Math.cos(angle)];
    surface(mat,12,8,(u,v)=>{
      const a=u*Math.PI*2,b=(v-.5)*Math.PI;
      const unit=[Math.cos(a)*Math.cos(b),Math.sin(a)*Math.cos(b),Math.sin(b)];
      const p=turn(unit.map((x,i)=>bend(x,round)*size[i]*.5));
      const d=turn(unit.map((x,i)=>bend(x,2-round)/size[i]));
      return [p.map((x,i)=>x+centre[i]),d];
    });
  }
  const sill=taxi?.965:bus?1.69:1.55, front=taxi?.85:bus?3.46:1.69;
  const half=taxi?.79:bus?1.16:.94, top=taxi?1.36:bus?2.846:2.24;
  const dash=front-(taxi?.27:.22),driver=taxi?-.392:bus?-.686:-.512;
  const seat=dash-(taxi?.69:.79),head=sill+(taxi?.196:.295);
  if(bus) {
    // Moulded dash cap, driver's instrument hood and defroster slots.
    pad(3,[dash-.068,0,sill-.127],[.509,half*2+.09,.335],.57,-.084);
    pad(3,[dash-.15,driver,sill-.028],[.374,.598,.286],.78,-.131);
    pad(3,[dash-.036,.416,sill-.032],[.346,1.31,.184],.53);
    for(const side of [-1,1]) for(let i=0;i<3;i++)
      pad(0,[dash+.052+i*.026,side*.569,sill+.022],[.012,.702,.014]);
  } else pad(3,[dash,0,sill-.042],[.45,half*2,.183],.41);
  pad(3,[seat-.08,0,sill-.38],[1.92,half*2,.11]);
  function chair(x,y,w,h) {
    pad(11,[x,y,sill-.108],[.165,w,.58],.43,.17);
    pad(11,[x+.208,y,sill-.312],[.54,w,.141],.48);
    for(const s of [-1,1]) {
      pad(3,[x-.052,y+s*.085,h-.111],[.019,.019,.19],.74);
      pad(11,[x+.06,y+s*w*.41,sill-.112],[.178,.127,.48],.55,.19);
    }
    pad(11,[x-.063,y,h],[.144,w*.596,.174],.49,.129);
  }
  chair(seat,driver,.51,head);
  if(!bus) chair(seat,-driver,.51,head);
  if(taxi) {
    // Inner door cards, weatherstrip and parcel shelf close the
    // opening through the rolled shell. The rear seat backs sit ahead
    // of the boot rather than disappearing into the painted sill.
    for(const side of [-1,1]) {
      pad(3,[-.184,side*.857,.765],[2.034,.122,.429],.18);
      pad(11,[-.191,side*.793,.714],[1.864,.033,.247],.29);
      pad(3,[-.178,side*.895,.977],[2.04,.062,.047],.33,-.015);
      pad(3,[-.096,side*.795,.831],[.457,.093,.069],.51);
    }
    pad(3,[-1.104,0,.948],[.309,1.81,.135],.32);
    pad(3,[.721,0,.905],[.243,1.816,.141],.24);
    // Taxi upholstery. The seat backs meet a shaped bench cushion.
    // Reinforced insets and stitched ribs catch light through the doors.
    pad(3,[-.941,0,.802],[.208,1.51,.532],.43,.24);
    pad(3,[-.623,0,.582],[.57,1.496,.246],.44);
    for(const side of [-1,1]) {
      pad(11,[-.866,side*.397,.806],[.128,.642,.414],.48,.24);
      pad(11,[-.616,side*.392,.672],[.515,.614,.158],.53);
      for(let i=-2;i<=2;i++) {
        const y=side*.392+i*.091;
        pad(3,[-.8,y,.835],[.014,.008,.308],.6,.24);
        pad(3,[-.622,y,.748],[.372,.008,.014],.6);
      }
      pad(3,[-.151,side*.138,.733],[.057,.05,.114],.37,-.34);
      pad(12,[-.157,side*.132,.778],[.036,.039,.025],.42,-.34);
      const h=seat-.072;
      pad(12,[h+.058,side*.392,head+.006],[.032,.22,.123],.47,.129);
      for(const inset of [-.117,.117])
        pad(12,[h+.071,side*.392+inset,head-.137],[.031,.02,.23],.63,.19);
    }
    // Raised transmission tunnel, moulded armrest and shifter with boot.
    pad(3,[.012,0,.628],[.936,.244,.193],.5);
    pad(3,[-.151,0,.743],[.445,.232,.208],.4);
    pad(12,[-.155,0,.838],[.422,.237,.051],.4);
    pad(3,[.167,0,.728],[.166,.164,.099],.57);
    pad(3,[.16,0,.793],[.032,.031,.176],.62,.12);
    pad(3,[.152,0,.883],[.063,.055,.062],.92);
    pad(3,[-.786,0,.796],[.132,.213,.441],.42,.24);
    for(const s of [-1,1]) pad(11,[-.966,s*.47,1.068],[.138,.32,.153]);
  } else if(bus) {
    // The scan only carries the outside of the coach. A person looking
    // through the windshield sees the reverse of the doors, sills and
    // fascia. Close the footwell and the full length of the saloon.
    pad(3,[-.645,0,1.072],[7.753,2.38,.094],.143);
    pad(3,[-4.473,0,1.366],[.172,2.385,.64],.24);
    pad(3,[3.083,0,1.319],[.225,2.372,.677],.36);
    pad(3,[3.17,0,2.562],[.175,2.295,.183],.38,.074);
    // Folding entrance. Locate both leaves by the side atlas jambs.
    // The paint stripe at the belt and each meeting stile stay opaque
    // when the glass breaks out of the side of the bus.
    for(const x of [2.302,2.735,3.151])
      pad(3,[x,1.208,2.051],[.091,.122,1.257],.245);
    for(const x of [2.512,2.944]) {
      pad(3,[x,1.202,1.623],[.428,.109,.183],.185);
      pad(3,[x,1.184,2.535],[.432,.134,.238],.24);
      pad(0,[x,1.154,1.784],[.397,.062,.047],.693);
    }
    pad(3,[3.176,1.049,2.049],[.152,.174,.893],.46,-.146);
    // Bent entry rail wraps around the fare box on the inside.
    surface(13,28,10,(u,v)=>{
      const phi=v*2*Math.PI;
      const x=2.979-.302*u;
      const y=1.133-.479*Math.sin(Math.PI*u)**.65;
      const z=1.433+u*.932;
      const d=[Math.cos(phi),Math.sin(phi),.324*Math.cos(phi)];
      return [[x+.022*d[0],y+.022*d[1],z+.022*d[2]],d];
    });
    pad(3,[3.037,driver,2.407],[.063,.742,.229],.4,.15);
    pad(0,[3.098,driver,2.519],[.038,.613,.037],.65);
    // Recessed door and ticket machine beside the steps.
    pad(3,[2.178,.958,1.389],[.22,.412,.81],.39);
    pad(0,[2.17,.958,1.824],[.25,.42,.18],.49,-.246);
    pad(3,[2.161,.958,1.888],[.189,.23,.086],.43,-.228);
    pad(3,[2.322,.349,1.444],[.154,.17,.69],.52);
    pad(0,[2.297,.349,1.799],[.149,.202,.095],.5);
    for(const side of [-1,1]) {
      pad(3,[-.565,side*1.193,1.376],[7.985,.071,.595],.126);
      pad(0,[-.597,side*1.164,1.663],[7.867,.05,.058],.29);
      pad(3,[3.292,side*1.144,2.064],[.118,.113,.92],.48,-.115);
      pad(0,[2.089,side*.424,1.771],[.047,.048,1.368],.35);
      pad(3,[2.059,side*.762,1.517],[.108,.742,.829],.4);
      pad(0,[2.077,side*.783,1.943],[.044,.75,.046],.65);
      for(let post=0;post<8;post++)
        pad(3,[2.343-.92*post,side*1.189,2.123],[.073,.087,.966],.38);
    }
    // Leave room ahead of the first bench for the fare box partition.
    // Mount the aisle poles through the benches and join the upper rail
    // to the existing pair at the entrance.
    for(const side of [-1,1]) {
      surface(13,1,10,(u,v)=>{
        const c=Math.cos(v*2*Math.PI),s=Math.sin(v*2*Math.PI);
        return [[2.089-6.108*u,side*.424+.014*c,2.422+.014*s],[0,c,s]];
      });
      for(let row=0;row<8;row++) {
        const x=1.54-row*.786,y=side*.742;
        pad(11,[x,y,1.568],[.143,.823,.922],.42,.148);
        pad(11,[x+.22,y,1.492],[.49,.815,.139],.53,-.043);
        if(row%2) pad(0,[x-.057,side*.424,2.099],[.04,.04,.715],.35);
        // The curved grip is fastened through the crown of the seat.
        surface(13,10,6,(u,v)=>{
          const a=Math.PI*u,b=Math.PI*2*v,r=.136+.016*Math.cos(b);
          const n=[Math.sin(b),Math.cos(a)*Math.cos(b),Math.sin(a)*Math.cos(b)];
          return [[x-.067+.016*n[0],side*.753+r*Math.cos(a),1.984+r*Math.sin(a)],n];
        });
      }
    }
  } else pad(11,[seat-.29,0,1.58],[.135,1.873,1.344],.212);
  if(taxi||bus) {
    // Cast the panel seam and the blades onto the final curved body.
    // The paint, rubber and glass are then deformed by the same cage.
    // The coach windshield is nearly vertical. Project in its plane
    // and use the same attachment code as the horizontal hood seams.
    const wind=bus?shell.map(({index,v})=>({index,v:v.map(([x,y,z])=>[y,z,x])})):null;
    const top=(x,y,panels=shell)=>{
      let z=-Infinity;
      for(const {v,index} of panels) for(let j=0;j<index.length;j+=3) {
        const a=v[index[j]],b=v[index[j+1]],c=v[index[j+2]];
        if(x>Math.max(a[0],b[0],c[0])||x<Math.min(a[0],b[0],c[0])) continue;
        const ax=b[0]-a[0],ay=b[1]-a[1],bx=c[0]-a[0],by=c[1]-a[1],dx=x-a[0],dy=y-a[1];
        const d=ax*by-ay*bx;
        if(Math.abs(d)<1e-8) continue;
        const u=(dx*by-dy*bx)/d,t=(ax*dy-ay*dx)/d;
        if(u>=-1e-6&&t>=-1e-6&&u+t<=1.000001) z=Math.max(z,a[2]*(1-u-t)+b[2]*u+c[2]*t);
      }
      if(!Number.isFinite(z)) throw Error(id+' detail missed shell at '+x+' '+y);
      return z;
    };
    function rib(path,m,width,height,rise,panels=shell,mat=3) {
      const strip=[];
      for(let i=0;i<=m;i++) {
        const u=i/m,[x,y]=path(u),[a,b]=path(u+.0001);
        const length=Math.hypot(a-x,b-y);
        strip.push([x,y,top(x,y,panels)+rise,(b-y)/length,(x-a)/length]);
      }
      surface(mat,m,6,(u,v)=>{
        const [x,y,z,nx,ny]=strip[Math.round(u*m)],theta=Math.PI*2*v;
        const w=Math.sin(theta),h=Math.cos(theta);
        const p=[x+w*width*nx,y+w*width*ny,z+h*height],d=[nx*w,ny*w,h];
        return panels===wind?[[p[2],p[0],p[1]],[h,d[0],d[1]]]:[p,d];
      });
    }
    if(bus) {
      // The centre engine cover releases separately from the fenders.
      for(const side of [-1,1]) {
        rib(u=>[3.606+1.042*u,side*(.83-.178*u)],40,.009,.006,.003);
        rib(u=>[4.648+.068*Math.sin(u*Math.PI/2),side*.652*Math.cos(u*Math.PI/2)],22,.009,.006,.004);
        rib(u=>[3.606,side*.83*u],24,.009,.007,.003);
        for(let i=0;i<6;i++) rib(u=>[3.714+i*.033,side*(.181+.241*u)],9,.009,.006,.004);
        // The circular sealed beam and chrome ring share the centre
        // of the photographed lamp. Project both onto the rolled wing.
        const lamp=(r,u)=>[side*(.815+.117*r*Math.cos(2*Math.PI*u)),1.074+.128*r*Math.sin(2*Math.PI*u)];
        rib(u=>lamp(1.14,u),36,.019,.016,.009,wind);
        rib(u=>lamp(1.03,u),36,.014,.017,.024,wind,0);
        // The bulbs use the same photographed glass as the body atlas,
        // with their own powered finish. Keep both in one draw.
        surface(14,36,6,(u,v)=>{
          const a=Math.PI*2*u,dy=v*Math.cos(a),dz=v*Math.sin(a);
          const [y,z]=lamp(v,u),x=top(y,z,wind)+.018+.036*(1-v*v);
          return [[x,y,z],[1,side*(.34+.56*dy),.51*dz],
            [(326.5-side*(70+9.4*dy))/545,(372-12.5*dz)/454]];
        });
        // Rolled rubber surrounds and two wipers rest on the curved glass.
        for(const z of [1.767,2.314])
          rib(u=>[side*1.148*u,z],30,.022,.017,.007,wind);
        rib(u=>[side*(1.148-.026*u),1.767+.547*u],18,.023,.02,.008,wind);
        rib(u=>[side*(.129+.875*u),1.867+.066*u],28,.014,.013,.024,wind);
        rib(u=>[side*(.208+.387*u),1.797+.103*u],14,.012,.014,.043,wind);
        const y=side*.208;
        pad(3,[top(y,1.797,wind)+.018,y,1.797],[.075,.061,.061],.71);
      }
      rib(u=>[0,1.767+.547*u],22,.026,.018,.012,wind);
    } else for(const side of [-1,1]) {
      rib(u=>[.897+1.236*u,side*(.756-.126*u-.042*u**4)],28,.006,.0037,.003);
      rib(u=>[2.133+.046*Math.sin(u*Math.PI/2),side*.588*Math.cos(u*Math.PI/2)],16,.006,.004,.003);
      rib(u=>[.897-.025*u,side*.756*(1-u)],18,.008,.006,.005);
      // Windshield gasket. The sides sweep outwards at the cowl.
      rib(u=>[.414+.425*u,side*(.723+.131*u-.017*u**6)],24,.016,.014,.006);
      rib(u=>[.414,side*.723*u],18,.012,.012,.006);
      rib(u=>[.839,side*.837*u],18,.015,.013,.006);
      const base=side*.37;
      rib(u=>[.776-.091*u,base-.334+.672*u],18,.012,.014,.017);
      rib(u=>[.844-.116*u,base-.29+.302*u],12,.009,.009,.039);
      pad(3,[.844,base-.29,top(.844,base-.29)+.023],[.043,.044,.058],.53);
    }
  }
  // Rim, column, split spokes and suspended rear-view mirror.
  const x=dash-.295,z=sill+.022;
  surface(3,28,8,(u,v)=>{
    const a=2*Math.PI*u,b=2*Math.PI*v,r=.19+.02*Math.cos(b);
    const c=Math.cos(a),s=Math.sin(a);
    return [[x+.52*s*r+.017*Math.sin(b),driver+c*r,z+.855*s*r-.01*Math.sin(b)],
      [.52*s*Math.cos(b)+.855*Math.sin(b),c*Math.cos(b),.855*s*Math.cos(b)-.52*Math.sin(b)]];
  });
  pad(3,[x+.081,driver,z-.058],[.29,.116,.122],.68,-.58);
  pad(3,[x,driver,z],[.045,.39,.052]);
  pad(3,[x-.042,driver,z-.071],[.051,.045,.18],.49,-.545);
  const mirror=front-(bus?.235:.58);
  pad(3,[mirror,0,top-.073],[.057,.267,.094],.52);
  pad(3,[mirror,0,top+.001],[.026,.028,.138],.69);
  return [...panes].map(([material,{v,tri}])=>{
    const bytes=Buffer.alloc(12+40*v.length+4*tri.length);
    [material,v.length,tri.length].forEach((value,i)=>bytes.writeInt32LE(value,4*i));
    v.forEach((p,i)=>p.forEach((value,j)=>bytes.writeFloatLE(value,12+40*i+j*4)));
    tri.forEach((index,i)=>bytes.writeInt32LE(index,12+40*v.length+4*i));
    return bytes;
  });
}
