// node --test Unreal/Tools/CheckStride.test.mjs
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {check,checkSurge,checkPawSpread,checkCoverBoom,coverPhases} from './CheckStride.mjs';

test('cover detects a boom reroute separately from a long wall pan',()=>{
    const take=end=>Array.from({length:287},(_,i)=>{
        const f=i+50;
        return 'Lens motion '+f+' time '+((f-48)/24).toFixed(3)+' pitch -73 yaw '+(f<299?179:-179)+
            ' boom '+(f<299?745.7:end);
    }).join('\r\n');
    const pan=take(703.8)+'\nCamera transition at 10.46 moved 156 cm, 2.0 degrees';
    assert.deepEqual(checkCoverBoom(pan).issues,[]);
    assert.match(checkCoverBoom(take(251.5)).issues[0],/f299.*745.7 to 251.5/);
    assert.match(checkCoverBoom(take(787.7)).issues[0],/f299/);
    assert.throws(()=>checkCoverBoom(take(251.5).replace(/Lens motion 299 [^\n]*\n/,'')),/f299/);
    assert.throws(()=>checkCoverBoom(take(NaN)),/f299/);
});

test('cover detects rapid boom reversals independently of yaw and single impacts',()=>{
    const take=(lengths,start=90)=>Array.from({length:287},(_,i)=>{
        const f=i+50, yaw=(179+2*i+180)%360-180;
        const boom=lengths[Math.max(0,Math.min(lengths.length-1,f-start))];
        return 'Lens motion '+f+' time '+((f-48)/24).toFixed(3)+' pitch -73 yaw '+yaw+' boom '+boom;
    }).join('\n');
    const pulse=[323.1,285.7,323.2,285.7,323.3,285.9,322.9,285.5,323.1];
    assert.match(checkCoverBoom(take(pulse)).issues[0],/reversals at f90 to f94/);
    assert.match(checkCoverBoom(take([285,322,285,322,285],332)).issues[0],/reversals at f332 to f336/);
    for(const lengths of [
        [689.2,729.5,693.2,716.7], // Impact, rebound and settle.
        [337.5,373.4,335.9,335.9,335.9,372,334.5], // Separate impacts.
        [320,355,390,425,460,495,530], // Long turn.
        [320,322,320,322,320,322,320], // Small corrections.
        Array.from({length:100},(_,i)=>330+52*Math.sin(i/9)) // Slow orbit.
    ]) assert.deepEqual(checkCoverBoom(take(lengths)).issues,[]);
});

test('cover checks every paw even after a different leg is lost',()=>{
    const take=Array.from({length:288},(_,i)=>
        'Foot bulk '+(i+1)+' mask 1 cut 2 ratios 0.971 0.000 0.985 1.006').join('\r\n');
    assert.deepEqual(checkPawSpread(take),{peak:1.006,issues:[]});
    const bad=take.replace('0.985','2.880');
    assert.match(checkPawSpread(bad).issues[0],/f1 leg 2 ratio 2.88/);
    assert.throws(()=>checkPawSpread(take.replace('0.985','NaN')),/invalid/);
    assert.throws(()=>checkPawSpread(take.replace('0.000','1.00')),/cut paw/);
    assert.throws(()=>checkPawSpread(take.split('\r\n').slice(0,-1).join('\r\n')),/288/);
    assert.throws(()=>checkPawSpread(take.replace('bulk 2 ','bulk 1 ')),/invalid/);
});

test('cover phases preserve torn paws and show onset before peak spread',()=>{
    const take=[1,2,3,4].map(f=>[
        ...['target','fit','strain','refill','seat','slide'].map(name=>
            'Foot phase '+f+' '+name+' mask 0 cut 2 ratios '+(name==='slide'?f:1)+' 0 1 1'),
        'Foot bulk '+f+' mask 1 cut 2 ratios '+f+' 0 1 1'
    ].join('\n')).join('\n');
    const rows=coverPhases(take);
    assert.deepEqual(rows.filter(s=>s.includes('leg 0 ')).map(s=>s.split(' ')[0]),['f1','f2','f3','f4']);
    assert.ok(!rows.some(s=>s.includes('leg 1 ')));
    assert.match(rows[2],/mask 0->1 cut 2 .*seat 1.000 slide 3.000 bulk 3.000/);
    assert.throws(()=>coverPhases(take.replace('ratios 1 0','ratios 1 1')),/invalid/);
    assert.throws(()=>coverPhases(take+'\n'+take),/invalid/);
    assert.deepEqual(coverPhases('Foot bulk 1 mask 0 cut 0 ratios 1 1 1 1'),[]);
});

test('surge separates the free stroke from drift and checks the whole route',()=>{
    const sequence=Array.from({length:216},(_,k)=>{
        const x=34*k;
        const legs=[2,3].map(i=>'Hindleg '+i+' frame '+(k+1)+' ground Street ankle V(X='+x+') knee V(0) hip V(X='+x+')');
        return legs.join('\n')+'\nFoot bulk '+(k+1)+' mask '+(k?0:12)+' cut 0';
    });
    const data=sequence.join('\n');
    const result=checkSurge(data);
    assert.equal(result.releases.length,2);
    assert.deepEqual(result.issues,[]);
    assert.equal(checkSurge(data.replace('ankle V(X=34)','ankle V(X=120)')).issues.length,1);
    assert.throws(()=>checkSurge(sequence.slice(0,-1).join('\n')),/missing heel/);
    assert.throws(()=>checkSurge(data.replace('mask 12','mask 8')),/no toe-off/);
});

function frame(f,{step=0,base=0,root=0,radius=100,speed=0,dt=.04,reset=0,seat=false,limbs=6}={}) {
    const vector=x=>x?'V(X='+x+')':'V(0)';
    const point=vector(root);
    const rows=['Stride state '+f+' dt '+dt+' radius '+radius+' speed '+speed+' vz 0 reset '+reset+' wall 0 preload 0'];
    for(let i=0;i<limbs;i++) rows.push('Flight sole '+f+' leg '+i+' root '+point+' ankle '+vector(base+step)+
        ' hip '+point+' knee '+point+' target V(0) hit Ground slot -1 plant '+(seat?'Ground':'None')+
        ' point V(0) held '+Number(seat)+' reach 1 fold 0 from '+vector(base));
    if(f>0) rows.push('Strider skin '+f+' triangles 13928 crossing pairs 0');
    return rows.join('\r\n');
}
const log=(...rows)=>rows.concat('LogExit: Exiting').join('\r\n');
const start=frame(0,{reset:1});

test('accepts actual translation, rejects a target snap during takeoff including a hidden reset',()=>{
    const push=frame(1,{root:20,speed:500,step:74});
    assert.deepEqual(check(log(start,push)).issues,[]);
    const broken=check(log(start,frame(1,{root:20,speed:500,step:75})));
    assert.equal(broken.issues.length,6);
    assert.match(broken.issues[0],/stroke 75.00 > 74.00/);
    const reset=check(log(start,frame(1,{reset:1,step:210})));
    assert.match(reset.issues[0],/unexpected reset/);
});
test('a fast descent cannot seat a foot above its vertical stroke',()=>{
    const drop=rise=>frame(1,{root:-20,speed:500,step:rise-20,seat:true})
        .replaceAll('X=','Z=').replace('vz 0','vz -500');
    assert.deepEqual(check(log(start,drop(54))).issues,[]);
    const broken=check(log(start,drop(60)));
    assert.equal(broken.issues.length,6);
    assert.match(broken.issues[0],/vertical catch 60.00 > 54.00/);
});
test('duration and scale come from the simulated step',()=>{
    assert.deepEqual(check(log(start,frame(1,{dt:.02,radius:50,step:13.5}))).issues,[]);
    assert.match(check(log(start,frame(1,{dt:.02,radius:50,step:13.6}))).issues[0],/13.60 > 13.50/);
});
test('receiver travel is excluded only for a grounded ankle',()=>{
    const released=frame(1,{root:200,base:200,step:2});
    const result=check(log(frame(0,{reset:1,seat:true}),released));
    assert.deepEqual(result.issues,[]);
    assert.equal(result.samples[0].world,202);
    assert.equal(result.samples[0].step,2);
    assert.match(check(log(start,released)).issues[0],/unexplained ankle origin/);
});
test('form entry separates genuine episodes while hidden gaps and missing limbs fail',()=>{
    const clean=check(log(start,frame(1),frame(5,{reset:1,root:300,base:300}),frame(6,{root:300,base:300})));
    assert.deepEqual(clean.starts,[0,5]);
    assert.deepEqual(clean.issues,[]);
    assert.throws(()=>check(log(start,frame(3))),/gap/);
    assert.throws(()=>check(log(start,frame(1,{limbs:5}))),/incomplete six-leg/);
    assert.throws(()=>check(log(start,frame(1),'Strider skin 2 triangles 13928 crossing pairs 0')),/missing pose/);
    assert.throws(()=>check(log(start,frame(1),frame(1))),/duplicate/);
    assert.throws(()=>check(log(start,frame(1,{base:2})).replace('V(X=2)','V(X=nan)')),/bad vector/);
});
test('a trailing camera sample after exit adds no new simulated pose',()=>{
    const data=check(log(start,frame(1),'Engine exit requested','Strider skin 2 triangles 13928 crossing pairs 0'));
    assert.equal(data.samples.length,6);
    assert.throws(()=>check(start+'\n'+frame(1)),/unfinished/);
});
test('legacy budgets require a known radius and frame rate and never override measured data',()=>{
    const old=log('-fps=24',start,frame(1,{step:80})).replace(/^Stride state .*$/gm,'').replace(/ from V\(.*?\)/g,'');
    assert.throws(()=>check(old),/radius/);
    const historical=check(old,100);
    assert.equal(historical.estimated,true);
    assert.match(historical.issues[0],/stroke/);
    assert.match(check(log(start,frame(1,{step:80})),1000).issues[0],/stroke/);
});
