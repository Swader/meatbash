#!/usr/bin/env node
// node CheckSupport.mjs [--check] Flight.log RouteLeap.log
// Loads are applied to the preceding verified seat before a new pose is
// generated. Receiver changes require a separate check at the moment of transfer.
import fs from 'node:fs';
const key=(f,form,leg,wall)=>[f,form,leg,wall].join('/');
function parse(log) {
    const seats=new Map(),loads=[],invalid=[],overlaps=[];
    const audit=new Map(),world=new Set(),intrusions=[],wheelHits=[],webHits=[];
    const flight=new Map(),replants=new Map(),chords=[],views=new Map();
    const xyz=s=>['X','Y','Z'].map(k=>Number(s.match(new RegExp(k+'=([^, )]+)'))?.[1]??0));
    for (const raw of log.split('\n')) {
        let m;
        if ((m=raw.match(/Strider skin (\d+) triangles (\d+) crossing pairs (\d+)/)))
            audit.set(+m[1],{faces:+m[2],pairs:+m[3]});
        else if ((m=raw.match(/Strider crossing (\d+) legs (\d+) (\d+) count (\d+)/)))
            overlaps.push({f:+m[1],a:+m[2],b:+m[3],count:+m[4]});
        else if ((m=raw.match(/Contact audit (\d+) body/))) world.add(+m[1]);
        else if ((m=raw.match(/Skin intrusion (\d+) (\w+) depth (\S+)/)))
            intrusions.push({f:+m[1],skin:m[2],depth:+m[3]});
        else if (raw.includes('Web transit ')) webHits.push(raw.slice(raw.indexOf('Web transit ')));
        else if (raw.includes('Wheel crossing ')) wheelHits.push(raw.slice(raw.indexOf('Wheel crossing ')));
        else if ((m=raw.match(/Flight sole (\d+) leg (\d+).*?ankle V\((.*?)\).*? fold (\S+)/)))
            flight.set(m[1]+'/'+m[2],{f:+m[1],leg:+m[2],ankle:xyz(m[3]),fold:+m[4]});
        else if ((m=raw.match(/Tread reseat (\d+) leg (\d+) .*?old V\((.*?)\) new /)))
            replants.set(m[1]+'/'+m[2],xyz(m[3]));
        else if ((m=raw.match(/Visible sole (\d+) leg (\d+) exposed (\d+) open (\d+)/))) {
            if (+m[4]>+m[3]) throw Error('bad visibility sample '+raw);
            views.set(m[1]+'/'+m[2],+m[4]);
        }
        else if (raw.includes('Joint chord ')) {
            const c=raw.match(/Joint chord (-?\d+) leg (\d+) joint (\w+) through (\S+) surface (\S+) (\S+) slot (-?\d+)/)
            if (!c||!(Number(c[4])>0)) throw Error('bad travel record '+raw)
            if (+c[1]>0) chords.push(c[0])
        }
        else if (raw.includes('cannot classify the published leg topology')) throw Error('unclassified leg topology');
        const pos=raw.indexOf('Tread ');
        if (pos<0) continue;
        const row=raw.slice(pos).trim().split(/\s+/);
        const [,type]=row;
        if (type==='invalid') {invalid.push(row.join(' '));continue;}
        if (type!=='seat'&&type!=='load') continue;
        const [f,form,leg,wall,receiver]=[2,4,6,8,10].map(i=>Number(row[i]));
        const k=key(f,form,leg,wall),info={f,form,leg,wall,receiver};
        if (![f,form,leg,wall,receiver].every(Number.isInteger)) throw Error('bad tread record '+raw);
        if (type==='load') {
            const force=Number(row[12]);
            if (row[11]!=='newtons'||!Number.isFinite(force)) throw Error('bad force '+raw);
            if (force>0) loads.push({...info,force});
            continue;
        }
        if (seats.has(k)) throw Error('duplicate seat '+k);
        const point=(tag,i)=>{
            const a=row.slice(i+1,i+4).map(Number);
            if (row[i]!==tag||a.length!==3||!a.every(Number.isFinite)) throw Error('bad '+tag+' at '+k);
            return a;
        };
        const slot=Number(row[12]);
        if (row[11]!=='slot'||!Number.isInteger(slot)) throw Error('bad instance '+raw);
        seats.set(k,{...info,slot,ankle:point('ankle',13),contact:point('contact',17),
            normal:point('normal',21),scale:point('scale',25),name:row.slice(30).join(' ')});
    }
    if (!seats.size) throw Error('no player Tread seat telemetry recorded');
    for (const x of overlaps) {
        if (!audit.has(x.f)) throw Error('missing Strider skin count for f'+x.f);
        audit.get(x.f).pairs--;
    }
    for (const [f,item] of audit) if (item.pairs!==0||!item.faces) throw Error('incomplete skin audit f'+f);
    return {seats,loads,invalid,audit,world,intrusions,wheelHits,webHits,overlaps,flight,replants,chords,views,
        district:log.includes('District walk '),
        complete:log.includes('LogExit: Exiting')&&!/Fatal error|Unhandled Exception/.test(log)};
}
function distance(before,after,field) {
    // The rotation drops out of both the norm and the dot product. The
    // normal is stored unscaled in receiver axes, unlike a local point.
    const delta=after[field].map((x,i)=>(x-before[field][i])*after.scale[i]);
    const normal=delta.reduce((sum,x,i)=>sum+x*after.normal[i],0);
    const tangent=Math.hypot(...delta.map((x,i)=>x-after.normal[i]*normal));
    return {tangent,normal};
}
function measure({seats,loads}) {
    const groups=new Map();
    for (const sample of loads) {
        const {f,form,leg,wall,receiver}=sample;
        const id='form '+form+(wall?' wall':' ground');
        if (!groups.has(id)) groups.set(id,{matched:[],released:0,changed:0,missing:[]});
        const r=groups.get(id),at=frame=>seats.get(key(frame,form,leg,wall));
        const a=at(f-1),b=at(f);
        if (!a||a.receiver!==receiver) {r.missing.push(sample);continue;}
        if (!b) {r.released++;continue;}
        if (a.receiver!==b.receiver||a.slot!==b.slot) {r.changed++;continue;}
        r.matched.push({...sample,slot:a.slot,name:a.name,ankle:distance(a,b,'ankle'),patch:distance(a,b,'contact')});
    }
    return groups;
}
function confirmed(data) {
    return data.loads.filter(x=>data.seats.get(key(x.f-1,x.form,x.leg,x.wall))?.receiver===x.receiver);
}
function check(data) {
    const errors=[];
    const {seats,loads,audit,overlaps,flight,replants}=data;
    if (!data.world.size) errors.push('missing skin clearance records');
    if (data.intrusions.length) errors.push(data.intrusions.length+' scenery intrusions');
    if (data.webHits.length) errors.push(data.webHits.length+' wing crossings between poses, first '+data.webHits[0]);
    if (data.wheelHits.length) errors.push(data.wheelHits.length+' wheel crossings, first '+data.wheelHits[0]);
    if (data.chords.length) errors.push(...data.chords);
    if (!data.complete) errors.push('replay did not exit cleanly');
    if (!loads.length) errors.push('no measured support loads');
    if (data.invalid.length) errors.push('retired or invalid receiver');
    const verified=confirmed(data);
    if (verified.length!==loads.length) errors.push((loads.length-verified.length)+' unpaired load records');
    // Colossus starts in a level crossing. It takes the first step
    // after 0.63 s. A seat alone is just a proposed placement. Count
    // only positive reactions on the same foot and body one tick later.
    if (data.district) {
        const opening=new Map();
        for (const x of verified) {
            if (x.form!==0||x.wall||x.f<1||x.f>12||x.leg<0||x.leg>=4) continue;
            const key=x.f;
            opening.set(key,(opening.get(key)??0)|(1<<x.leg));
        }
        const bearing=[...opening.values()].filter(mask=>mask===15).length;
        if (!bearing) errors.push('Colossus never carried weight on all four feet before the first step');
    }
    const pressure=new Set(verified.filter(x=>x.form===2).map(x=>[x.f-1,x.leg].join('/')));
    const occupied=new Set([...seats.values()].map(x=>x.f));
    for (const x of verified) {
        const f=x.f-1;
        // The first presented UE replay frame is 1. Frame 0 is warmup.
        if (x.form!==2||f<=0) continue;
        if (!audit.has(f)) {
            errors.push('missing loaded triangle audit at f'+f);
            break;
        }
    }
    for (const pose of flight.values()) {
        if (pose.fold>.28&&!audit.has(pose.f)) {
            errors.push('missing airborne triangle audit at f'+pose.f);
            break;
        }
    }
    for (const x of overlaps) {
        const both=pressure.has(x.f+'/'+x.a)&&pressure.has(x.f+'/'+x.b);
        const folded=!occupied.has(x.f)&&[x.a,x.b].some(i=>flight.get(x.f+'/'+i)?.fold>.28);
        if (both||folded) errors.push((both?'loaded':'folded airborne')+
            ' intersection f'+x.f+' legs '+x.a+'/'+x.b+' triangles '+x.count);
    }
    for (const x of verified) {
        const {f,leg,form,wall,receiver}=x;
        const a=seats.get(key(f-1,form,leg,wall)),b=seats.get(key(f,form,leg,wall));
        if (!b) continue; // normal release
        let travel;
        if (a.receiver===b.receiver&&a.slot===b.slot) {
            travel=distance(a,b,'ankle').tangent;
        } else {
            // A holder change alone says nothing about ankle drift.
            // In an explicit reseat the old ankle has already been
            // transported by its holder. Compare the actual final ankle
            // on this same tick, never the requested stance target.
            const prior=replants.get(f+'/'+leg),pose=flight.get(f+'/'+leg);
            if (form!==2||wall||!prior||!pose) continue;
            travel=Math.hypot(...pose.ankle.map((v,k)=>v-prior[k]));
        }
        // A wall sole may be 1 cm either side of the same target.
        // On the ground use Stride's existing 3.1 cm contact tolerance.
        // The pressure point itself may roll across the planted sole.
        if (travel>(wall?2.:3.1)+.001) errors.push('loaded ankle f'+f+' form '+form+
            ' leg '+leg+' receiver '+receiver+'['+a.slot+'] '+fmt(x.force)+' N, '+fmt(travel)+' cm');
    }
    return errors;
}
const fmt=x=>x.toFixed(2);
function report(path,data) {
    console.log('\n'+path+'   seats '+data.seats.size+'   loads '+data.loads.length+'   invalid '+data.invalid.length);
    for (const s of data.invalid.slice(0,3)) console.log('  '+s);
    const held=new Set(confirmed(data).filter(x=>x.form===2).map(x=>[x.f-1,x.leg].join('/')));
    const occupied=new Set([...data.seats.values()].map(x=>x.f));
    if (data.views.size) {
        // Count only frames with a force on that exact leg next tick.
        // This is a geometric camera diagnostic, not visual approval.
        const frames=new Map(),streaks=new Map(),loaded=new Map(),visible=new Map();
        let best=0;
        for(const x of confirmed(data).filter(x=>x.wall&&x.form!==0)) {
            const f=x.f-1,k=f+'/'+x.leg;
            if(!frames.has(f)) frames.set(f,0);
            loaded.set(f,(loaded.get(f)??0)|(1<<x.leg));
            if((data.views.get(k)??0)<3) continue;
            visible.set(f,(visible.get(f)??0)|(1<<x.leg));
            frames.set(f,frames.get(f)+1);
            const run=1+(streaks.get((f-1)+'/'+x.leg)??0);
            best=Math.max(best,run);
            streaks.set(k,run);
        }
        const count=n=>[...frames.values()].filter(x=>x>=n).length;
        if(frames.size) console.log('  visible skin near loaded wall contacts in '+count(1)+'/'+frames.size+
            ' frames   two or more '+count(2)+'   longest single leg '+best+' frames');
        // Leg ids progress around the body. Hands are 0 and 5,
        // driving heels 2 and 3. Two heels can hide both hands.
        const fraction=condition=>{
            const n=map=>[...map.values()].filter(condition).length;
            return n(visible)+'/'+n(loaded);
        };
        if(frames.size) console.log('  visible loaded foreleg '+fraction(m=>m&33)+
            '   foreleg and heel '+fraction(m=>(m&33)&&(m&12))+
            '   opposite pair '+fraction(m=>((m&1)&&(m&8))||((m&32)&&(m&4))));
    }
    if (data.world.size) {
        const air=[...data.world].filter(f=>!occupied.has(f));
        const unsupported=data.intrusions.filter(x=>!occupied.has(x.f));
        console.log('  world audit '+data.world.size+' frames   unseated frames '+air.length+
            '   intrusions '+data.intrusions.length+'   unseated intrusions '+unsupported.length);
        for (const x of unsupported.sort((a,b)=>b.depth-a.depth).slice(0,3))
            console.log('  f'+x.f+' '+x.skin+' intrusion '+fmt(x.depth)+' cm');
    }
    if (data.audit.size) {
        const unloaded=data.overlaps.filter(x=>!occupied.has(x.f));
        const both=data.overlaps.filter(x=>held.has(x.f+'/'+x.a)&&held.has(x.f+'/'+x.b));
        console.log('  leg audit '+data.audit.size+' frames   intersecting pairs '+data.overlaps.length+
            '   without seats '+unloaded.length+'   both loaded '+both.length);
        for (const x of unloaded.sort((a,b)=>b.count-a.count).slice(0,3))
            console.log('  f'+x.f+' legs '+x.a+'/'+x.b+' triangles '+x.count);
    }
    for (const [id,r] of measure(data)) {
        const m=r.matched.sort((a,b)=>b.ankle.tangent-a.ankle.tangent);
        console.log(id+'   matched '+m.length+'   released '+r.released+'   changed '+r.changed+'   unpaired '+r.missing.length);
        for (const x of r.missing.slice(0,3)) console.log('  unpaired f'+x.f+' leg '+x.leg+' receiver '+x.receiver+' force '+fmt(x.force)+' N');
        if (!m.length) continue;
        console.log('  ankle tangent p95 '+fmt(m[Math.floor(.05*m.length)].ankle.tangent)+' cm');
        const normal=m.reduce((v,x)=>Math.abs(x.ankle.normal)>Math.abs(v.ankle.normal)?x:v);
        for (const x of new Set([...m.slice(0,3),normal]))
            console.log('  f'+x.f+' leg '+x.leg+' '+x.name+'['+x.slot+'] '+fmt(x.force)+' N'+
                '   ankle tangent/normal '+fmt(x.ankle.tangent)+'/'+fmt(x.ankle.normal)+
                ' cm   patch '+fmt(x.patch.tangent)+'/'+fmt(x.patch.normal)+' cm');
    }
}
const enforce=process.argv.includes('--check'), files=process.argv.slice(2).filter(x=>x!=='--check');
if (!files.length) {
    console.error('Usage: node CheckSupport.mjs [--check] Flight.log [other logs...]');
    process.exitCode=2;
}
for (const path of files) {
    try {
        const data=parse(fs.readFileSync(path,'utf8'));
        report(path,data);
        if (enforce) {
            const errors=check(data);
            console.log((errors.length?'FAIL ':'PASS ')+path+'   violations '+errors.length);
            for (const issue of errors.slice(0,12)) console.log('  '+issue);
            if (errors.length) process.exitCode=1;
        }
    }
    catch (e) {console.error(path+'   '+e.message);process.exitCode=1;}
}
console.log('Ground loads use normal pressure. Wall loads use total force including shear and release impulse.');
console.log('Patch travel can include rolling skin. A slot retired and reused in one tick cannot be distinguished.');
