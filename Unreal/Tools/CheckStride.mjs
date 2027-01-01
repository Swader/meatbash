#!/usr/bin/env node
// node CheckStride.mjs [--check] Flight.log RouteStriderClimb.log
// Historical Wing logs need --radius CM. Only estimates use root travel as
// velocity. Do not substitute this test for CheckSupport or scene clearances.
import fs from 'node:fs';
import {pathToFileURL} from 'node:url';
import {resolve} from 'node:path';

const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const norm=a=>Math.hypot(...a);
const dist=(a,b)=>norm(sub(a,b));
const fmt=x=>x.toFixed(2);
const key=s=>'f'+s.f+' leg '+s.i;
const epsilon=.03; // ToCompactString rounds each world coordinate to 0.01 cm.
function point(value) {
    const xyz=[0,0,0],seen=new Set();
    if(value==='0') return xyz;
    for(const entry of value.split(/,\s*/)) {
        const [axis,num]=entry.split('=');
        const j=['X','Y','Z'].indexOf(axis);
        if(j<0||seen.has(j)||!num||!Number.isFinite(+num)) throw Error('bad vector '+value);
        xyz[j]=+num;
        seen.add(j);
    }
    return xyz;
}
function parse(log) {
    const poses=new Map(),states=new Map(),audit=new Set();
    // UE takes a last camera audit after RequestExit, without a new physics tick.
    for(const line of log.split(/Engine exit requested/)[0].split(/\r?\n/)) {
        let v;
        if((v=line.match(/Strider skin (\d+) triangles/))) audit.add(+v[1]);
        if(line.includes('Stride state ')) {
            v=line.match(/Stride state (-?\d+) dt (\S+) radius (\S+) speed (\S+) vz (\S+) reset ([01]) wall ([01]) preload (\S+)/);
            if(!v||!v.slice(1).map(Number).every(Number.isFinite)) throw Error('malformed Stride state');
            const [f,dt,r,speed,vz,reset,wall,preload]=v.slice(1).map(Number);
            if(dt<=0||r<=0||speed+.002<Math.abs(vz)||states.has(f)) throw Error('invalid or duplicate state f'+f);
            states.set(f,{dt,r,speed,vz,reset,wall,preload});
        }
        if(!line.includes('Flight sole ')) continue;
        v=line.match(/Flight sole (-?\d+) leg (\d+) root V\((.*?)\) ankle V\((.*?)\) hip V\((.*?)\) knee V\((.*?)\).*? plant (\S+) point .*? held ([01]) reach ([01]) fold (\S+)(?: from V\((.*?)\))?/);
        if(!v) throw Error('malformed Flight sole');
        const f=+v[1],i=+v[2],fold=+v[10];
        if(!(fold>=0&&fold<=1)||i>5) throw Error('invalid leg or fold at f'+f);
        if(!poses.has(f)) poses.set(f,[]);
        const legs=poses.get(f);
        if(legs[i]) throw Error('duplicate f'+f+' leg '+i);
        const [root,a,h,k]=v.slice(3,7).map(point);
        legs[i]={f,i,root,a,h,k,fold,held:v[7]!=='None'&&+v[8]&&+v[9],from:v[11]&&point(v[11])};
    }
    if(!poses.size) throw Error('no complete Strider telemetry, record a Strider climb or glide');
    if(states.size&&states.size!==poses.size) throw Error('state coverage mismatch');
    for(const f of audit) if(f>0&&!poses.has(f)) throw Error('missing pose f'+f);
    if(!log.includes('LogExit: Exiting')||/Fatal error|Unhandled Exception/.test(log)) throw Error('unfinished replay');
    return {poses,states};
}
export function check(log,legacyRadius) {
    const {poses,states}=parse(log);
    const estimated=!states.size;
    const fps=Number(log.match(/-fps=(\S+)/i)?.[1]);
    if(estimated&&!(legacyRadius>0&&Number.isFinite(legacyRadius)&&fps>0&&Number.isFinite(fps)))
        throw Error('historical log requires explicit --radius CM and capture -fps');
    const samples=[],issues=[],starts=[];
    let prev,prior;
    for(const [f,legs] of poses) {
        if(legs.filter(Boolean).length!==6) throw Error('incomplete six-leg frame f'+f);
        const state=states.get(f);
        if(!estimated&&(!state||legs.some(x=>!x.from))) throw Error('incomplete stride metadata f'+f);
        if(legs.some(x=>dist(x.root,legs[0].root)>epsilon)) throw Error('inconsistent root f'+f);
        if(prev&&f<=prev[0].f) throw Error('out of order f'+f);
        if(prev&&f!==prev[0].f+1&&!state?.reset) throw Error('unexplained pose gap f'+f);
        // Form entry initializes all six joints. A reset during a
        // continuous pose stream is itself a discontinuity.
        if(prev&&state?.reset&&f===prev[0].f+1) issues.push('unexpected reset f'+f);
        if(!prev||f!==prev[0].f+1) {
            starts.push(f);
            prev=legs;prior=state;
            continue;
        }
        const dt=state?.dt??1/fps,r=state?.r??legacyRadius;
        const delta=sub(legs[0].root,prev[0].root);
        const speed=state?.speed??norm(delta)/dt,vz=state?.vz??delta[2]/dt;
        const flat=Math.sqrt(Math.max(0,speed*speed-vz*vz));
        const free=dt*(13.5*r+speed);
        const reach=dt*(7.2*r+flat+Math.max(0,-vz));
        for(const x of legs) {
            const b=prev[x.i],base=x.from??b.a;
            const relative=p=>norm(sub(sub(x[p],b[p]),delta));
            const step=dist(x.a,base);
            const phase=f<=0?'setup':state?.wall?'wall':state?.preload||prior?.preload?'push':
                x.fold>.28?'fold':b.held&&!x.held?'release':!b.held&&x.held?'land':x.held?'held':'swing';
            // In a landing probe, only the downward seating adjustment
            // is additional. Its maximum gain is measured by the actual
            // vertical displacement. A horizontal jump gets no credit.
            const seat=x.held&&!b.held?Math.min(.044*r,Math.max(0,base[2]-x.a[2])):0;
            const limit=Math.max(free,reach)+seat;
            const s={f,i:x.i,phase,step,limit,r,world:dist(x.a,b.a),ankle:relative('a'),
                hip:relative('h'),knee:relative('k'),span:dist(x.h,x.a),thigh:dist(x.h,x.k),shin:dist(x.k,x.a)};
            samples.push(s);
            if(!b.held&&dist(base,b.a)>epsilon) issues.push(key(s)+' unexplained ankle origin shift '+fmt(dist(base,b.a)));
            if(step>limit+epsilon) issues.push(key(s)+' '+phase+' stroke '+fmt(step)+' > '+fmt(limit)+' cm');
            // A descent onto a higher ledge is still bounded by the
            // vertical extension speed. Tangential travel cannot help
            // an airborne ankle step up through the underside.
            if(state&&!state.wall&&vz<-146&&x.held&&!b.held) {
                const rise=x.a[2]-base[2]-delta[2];
                if(rise>dt*13.5*r+epsilon)
                    issues.push(key(s)+' vertical catch '+fmt(rise)+' > '+fmt(dt*13.5*r)+' cm');
            }
            for(const [part,factor] of [['span',3.43],['thigh',1.76],['shin',2.36]])
                if(s[part]>factor*r+epsilon) issues.push(key(s)+' '+part+' '+fmt(s[part])+' > '+fmt(factor*r)+' cm');
        }
        prev=legs;prior=state;
    }
    if(!samples.length) throw Error('no continuous frames');
    return {estimated,samples,issues,starts};
}

// Cover and Counter start on four feet. The leg centres can
// look healthy while points on one paw stay on a distant obstacle.
// PadBulk measures the spatial spread of the same rest vertices.
export function checkPawSpread(log,frames=288) {
    let count=0,peak=0,first;
    for(const [,frame,cut,text] of log.matchAll(/Foot bulk (\d+) mask \d+ cut (\d+) ratios ([^\r\n]+)/g)) {
        const pads=text.trim().split(/\s+/).map(Number);
        if(+frame!==++count||pads.length!==4||!pads.every(Number.isFinite))
            throw Error('invalid paw sample at f'+frame);
        for(const [leg,ratio] of pads.entries()) {
            if(+cut&(1<<leg)) {
                if(ratio!==0) throw Error('cut paw retained at f'+frame+' leg '+leg);
                continue;
            }
            peak=Math.max(peak,ratio);
            if(!first&&ratio>2) first='paw spread above twice rest at f'+frame+' leg '+leg+' ratio '+ratio;
        }
    }
    if(count!==frames) throw Error('expected '+frames+' paw samples, got '+count);
    return {peak,issues:first?[first]:[]};
}

// Optional Cover receipts. The published Foot bulk gate above stays
// independent, including for recordings made before this diagnostic.
export function coverPhases(log) {
    if(!log.includes('Foot phase ')) return [];
    const phases=['target','fit','strain','refill','seat','slide','bulk'];
    const frames=new Map(),reports=[];
    for(const [,kind,frame,stage,mask,cut,text] of log.matchAll(/Foot (phase|bulk) (\d+) (?:([a-z]+) )?mask (\d+) cut (\d+) ratios ([^\r\n]+)/g)) {
        const name=kind==='bulk'?'bulk':stage,values=text.trim().split(/\s+/).map(Number);
        if(!frames.has(+frame)) frames.set(+frame,{});
        const data=frames.get(+frame);
        if(!phases.includes(name)||data[name]||values.length!==4||
           values.some((v,i)=>!Number.isFinite(v)||v<0||((+cut&(1<<i))&&v!==0)))
            throw Error('invalid cover phase '+name+' at f'+frame);
        data[name]={mask:+mask,cut:+cut,values};
    }
    for(let leg=0;leg<4;leg++) {
        const held=[...frames].filter(([,d])=>d.bulk&&!(d.bulk.cut&(1<<leg)));
        if(!held.length) continue;
        const peak=held.reduce((a,b)=>a[1].bulk.values[leg]>=b[1].bulk.values[leg]?a:b);
        const first=held.find(([,d])=>d.bulk.values[leg]>2);
        const selected=new Set(first?[first[0]-2,first[0]-1,first[0],peak[0]]:[peak[0]]);
        for(const [frame,d] of held) if(selected.has(frame)) {
            const row=phases.map(name=>name+' '+(d[name]?d[name].values[leg].toFixed(3):'missing')).join(' ');
            reports.push('f'+frame+' leg '+leg+' mask '+(d.target?.mask??'?')+'->'+d.bulk.mask+' cut '+d.bulk.cut+' '+row);
        }
    }
    return reports;
}

// In the 24 Hz Cover recording the carrier starts at 88 cm and
// can shrink on injury. Its carried eye keeps the previous boom
// length, even when the player moves or the camera turns. A change
// of length alone is a lower bound on travel from that carried eye.
export function checkCoverBoom(log) {
    const step=88*11.4/24, tolerance=.10+.01; // Two rounded boom lengths and the ResolveStep allowance.
    let next=50,previous,peak=0,worst,first;
    // Two back-and-forth cycles at 24 Hz, each move over half the travel
    // budget. A single impact, rebound and settle can use three moves.
    const rapid=step*.5+tolerance;
    let direction=0,alternating=0,reversals;
    for(const [,id,time,pitch,yaw,length] of log.matchAll(/Lens motion (\d+) time (\S+) pitch (\S+) yaw (\S+) boom (\S+)/g)) {
        if(+id!==next||![time,pitch,yaw,length].map(Number).every(Number.isFinite)||+length<=0)
            throw Error('invalid cover lens sample at f'+next);
        ++next;
        if(previous!==undefined) {
            const delta=+length-previous, change=Math.abs(delta);
            const sign=change>rapid?Math.sign(delta):0;
            alternating=sign===0?0:sign===-direction?alternating+1:1;
            direction=sign;
            if(!reversals&&alternating===4)
                reversals='cover boom reversals at f'+(+id-alternating)+' to f'+id+' ('+time+
                    ' s) with four alternating moves over '+fmt(rapid)+' cm';
            if(change>peak) {peak=change;worst=+id;}
            if(!first&&change>step+tolerance)
                first='cover boom at f'+id+' ('+time+' s) changed from '+previous+' to '+length+' cm in one step';
        }
        previous=+length;
    }
    if(next!==337) throw Error('expected cover lens frames 50 through 336');
    return {peak,worst,issues:[first,reversals].filter(Boolean)};
}

// The standard 24 Hz, 100 kg flood run. Measure the heel against
// its own hip so that the current can carry the whole animal.
export function checkSurge(log) {
    const legs=[new Map(),new Map()],masks=new Map();
    for(const line of log.split(/\r?\n/)) {
        const foot=line.match(/Hindleg ([23]) frame (\d+) ground .*? ankle V\((.*?)\) knee V\(.*?\) hip V\((.*?)\)/);
        if(foot) {
            const leg=legs[+foot[1]-2],f=+foot[2];
            if(leg.has(f)) throw Error('repeated heel at f'+f);
            leg.set(f,sub(point(foot[3]),point(foot[4])));
        }
        const state=line.match(/Foot bulk (\d+) mask (\d+) cut (\d+)/);
        if(state) {
            if(masks.has(+state[1])||+state[3]!==0) throw Error('invalid support sample at f'+state[1]);
            masks.set(+state[1],+state[2]);
        }
    }
    const releases=[],issues=[];
    for(const [index,leg] of legs.entries()) {
        const i=index+2,bit=1<<i;
        const before=releases.length;
        for(let f=1;f<=216;f++) {
            if(!leg.has(f)||!masks.has(f)) throw Error('missing heel or support at f'+f+' leg '+i);
            if(f===1||!(masks.get(f-1)&bit)||(masks.get(f)&bit)) continue;
            const travel=dist(leg.get(f),leg.get(f-1));
            const sample={f,i,travel};
            releases.push(sample);
            // The uninjured hind pad releases at 0.61 of the 88 cm
            // radius. A whole stance of motion in one tick is a snap.
            if(travel>.61*88+epsilon) issues.push(key(sample)+' heel travelled '+fmt(travel)+' cm relative to hip');
        }
        if(releases.length===before) throw Error('no toe-off for leg '+i);
    }
    return {releases,issues};
}

function report(path,result) {
    const {estimated,samples,issues,starts}=result;
    console.log(path+'   '+(estimated?'ESTIMATED':'MEASURED')+'   transitions '+samples.length+'   starts '+starts.join(','));
    for(const part of ['step','ankle','knee','hip']) {
        const list=samples.slice().sort((a,b)=>a[part]-b[part]),max=list.at(-1);
        const stats=[.50,.95,.99,1].map(p=>fmt(list[Math.ceil(p*list.length)-1][part])).join('/');
        console.log('  '+(part==='step'?'ankle from receiver':'root-relative '+part)+' p50/p95/p99/max cm '+stats+' at '+key(max));
    }
    console.log('  violations '+issues.length);
    for(const issue of issues.slice(0,18)) console.log('  '+issue);
}
if(process.argv[1]&&pathToFileURL(resolve(process.argv[1])).href===import.meta.url) {
    let radius,enforce=false,surge=false,cover=false;
    const files=[],args=process.argv.slice(2);
    while(args.length) {
        const arg=args.shift();
        if(arg==='--check') enforce=true;
        else if(arg==='--surge') surge=true;
        else if(arg==='--cover') cover=true;
        else if(arg==='--radius') radius=Number(args.shift());
        else files.push(arg);
    }
    if(!files.length||(cover&&(surge||radius!==undefined))) {
        console.error('Usage: node CheckStride.mjs [--check] [--cover | --surge | --radius cm] replay.log [other replays...]');
        process.exitCode=2;
    }
    for(const path of files) {
        try {
            const log=fs.readFileSync(path,'utf8');
            const result=cover?checkPawSpread(log):surge?checkSurge(log):check(log,radius);
            if(cover) {
                console.log(path+'   peak paw spread ratio '+fmt(result.peak));
                for(const row of coverPhases(log)) console.log('  '+row);
                const boom=checkCoverBoom(log);
                console.log('  peak boom change '+fmt(boom.peak)+' cm'+(boom.worst?' at f'+boom.worst:''));
                result.issues.push(...boom.issues);
                for(const issue of result.issues) console.log('  '+issue);
            } else if(surge) {
                const peak=result.releases.reduce((a,b)=>a.travel>b.travel?a:b);
                console.log(path+'   toe-offs '+result.releases.length+'   peak '+fmt(peak.travel)+' cm at '+key(peak));
                for(const issue of result.issues) console.log('  '+issue);
            } else report(path,result);
            if(enforce&&result.issues.length) process.exitCode=1;
        } catch(e) {console.error(path+'   '+e.message);process.exitCode=1;}
    }
}
