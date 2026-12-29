// The coach uses one side of the atlas twice. Split only the sign lettering
// on the mirrored flank. Keep the paint, wheels and windows in place.
export function coachSign(section) {
  if(section.readUInt32LE(0)!==6) return section;
  const n=section.readUInt32LE(4), end=12+40*n;
  const vertices=Array.from({length:n},(_,i)=>section.subarray(12+40*i,12+40*(i+1)));
  const indices=[];
  const uv=(i,k)=>vertices[i].readFloatLE(4*k);
  function divide(poly,k,cut,direction) {
    const inside=[],outside=[];
    let a=poly.at(-1), da=(uv(a,k)-cut)*direction;
    for(const b of poly) {
      const db=(uv(b,k)-cut)*direction;
      if(da*db<0) {
        const point=Buffer.from(vertices[a]), t=da/(da-db);
        for(let j=0;j<8;j++) point.writeFloatLE(uv(a,j)+t*(uv(b,j)-uv(a,j)),4*j);
        inside.push(vertices.length);
        outside.push(vertices.length);
        vertices.push(point);
      }
      if(db>=0) inside.push(b);
      if(db<=0) outside.push(b);
      a=b;
      da=db;
    }
    return [inside,outside];
  }
  function emit(poly) {
    for(let i=2;i<poly.length;i++) indices.push(poly[0],poly[i-1],poly[i]);
  }
  const limits=[[6,.414,1],[6,.702,-1],[7,.217,1],[7,.267,-1]];
  let mirrored=0;
  for(let offset=end;offset<section.length;offset+=12) {
    let area=[0,4,8].map(x=>section.readUInt32LE(offset+x));
    if(area.every(i=>uv(i,1)<-1)&&limits.every(([k,c,d])=>area.some(i=>(uv(i,k)-c)*d>0))) {
      for(const plane of limits) {
        const [inner,outer]=divide(area,...plane);
        emit(outer);
        area=inner;
        if(!area.length) break;
      }
      area=area.map(i=>{
        const q=Buffer.from(vertices[i]);
        q.writeFloatLE(1.116-uv(i,6),24);
        return vertices.push(q)-1;
      });
      mirrored+=area.length;
    }
    emit(area);
  }
  if(!mirrored) return section;
  const header=Buffer.from(section.subarray(0,12));
  header.writeUInt32LE(vertices.length,4);
  header.writeUInt32LE(indices.length,8);
  const triangles=Buffer.alloc(4*indices.length);
  indices.forEach((value,i)=>triangles.writeUInt32LE(value,4*i));
  return Buffer.concat([header,...vertices,triangles]);
}
