// Run from the repository root with node --test Unreal/Tools/CheckSupport.test.mjs
import {test,after} from 'node:test';
import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import fs from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';

const tool=join(import.meta.dirname,'CheckSupport.mjs');
const dir=fs.mkdtempSync(join(tmpdir(),'check-support-'));
const path=join(dir,'fixture.log');
after(()=>{
    if(fs.existsSync(path)) fs.unlinkSync(path);
    fs.rmdirSync(dir);
});
function replay(lines,expected,pattern) {
    fs.writeFileSync(path,lines.map(s=>'[24]LogTemp: Display: '+s).join('\r\n')+'\r\n');
    const {status,stdout,stderr,error}=spawnSync(process.execPath,[tool,'--check',path],{encoding:'utf8'});
    if(error) throw error;
    assert.equal(status,expected,stdout+stderr);
    assert.match(stdout+stderr,pattern);
}
const pass=(lines,pattern=/PASS .*violations 0/)=>replay(lines,0,pattern);
const fail=(lines,pattern)=>replay(lines,1,pattern);
const exit='LogExit: Exiting';
const world=f=>'Contact audit '+f+' body 28210';
const skin=(f,pairs=0)=>'Strider skin '+f+' triangles 13928 crossing pairs '+pairs;
const crossing=f=>'Strider crossing '+f+' legs 0 5 count 627 sections 0 0';
const seat=(f,{leg=0,wall=0,id=11,slot=-1,ankle='0 0 0',patch='0 0 0'}={})=>
    'Tread seat '+f+' form 2 leg '+leg+' wall '+wall+' receiver '+id+' slot '+slot+
    ' ankle '+ankle+' contact '+patch+' normal 0 1 0 scale 2 3 4 on Floor';
const load=(f,{leg=0,wall=0,id=11,n=690}={})=>
    'Tread load '+f+' form 2 leg '+leg+' wall '+wall+' receiver '+id+' newtons '+n;
const sole=(f,ankle,fold)=>'Flight sole '+f+' leg 0 ankle V('+ankle+') held 1 reach 1 fold '+fold;
const first=[world(1),seat(1),skin(1),load(2),world(2),skin(2)];
test('A giant has to bear weight on four feet at once before walking',()=>{
    const district=['District walk 0.50 mass 32000',world(1),world(2)];
    const planted=f=>[0,1,2,3].map(leg=>seat(f,{leg}).replace('form 2','form 0'));
    const loaded=(f,leg)=>load(f,{leg}).replace('form 2','form 0');
    const start=[...district,...planted(0),...planted(1),...planted(2)];
    const four=[0,1,2,3].map(leg=>loaded(1,leg));
    pass([...start,...four,exit]);
    fail([...start,loaded(1,2),exit],/never carried weight/);
    fail([...start,...four.slice(0,3),loaded(2,3),exit],/never carried weight/);
    fail([...start,...four.slice(0,3),four[2],exit],/never carried weight/);
});

test('two visible heels do not count as a visible diagonal with a hidden hand',()=>{
    const wall=[world(1),skin(1),world(2),skin(2)];
    for(const leg of [0,2,3,5]) wall.push(seat(1,{leg,wall:1}),load(2,{leg,wall:1,n:leg===5?0:100}));
    const sample=(leg,n)=>'Visible sole 1 leg '+leg+' exposed 12 open '+n;
    const pose=[...wall,sample(2,8),sample(3,8),sample(5,9)];
    pass([...pose,sample(0,2),exit],/foreleg 0\/1 +foreleg and heel 0\/1 +opposite pair 0\/1/);
    pass([...pose,sample(0,3),exit],/foreleg 1\/1 +foreleg and heel 1\/1 +opposite pair 1\/1/);
});
test('ground tangent uses current receiver scale, normal motion and rolling patch stay separate',()=>{
    pass([...first,seat(2,{ankle:'0 2 .775',patch:'10 0 0'}),exit],/ankle tangent\/normal 3\.10\/6\.00 cm +patch 20\.00\/0\.00/);
    fail([...first,seat(2,{ankle:'0 2 .78'}),exit],/loaded ankle f2 .*3\.12 cm/);
});
test('wall tolerance includes two one-centimetre contact offsets',()=>{
    const wall=[world(1),skin(1),seat(1,{wall:1}),load(2,{wall:1}),world(2),skin(2)];
    pass([...wall,seat(2,{wall:1,ankle:'1 4 0'}),exit]);
    fail([...wall,seat(2,{wall:1,ankle:'1.01 4 0'}),exit],/loaded ankle f2 .*2\.02 cm/);
});
test('release and changed receiver use final ankle relative to transported old ankle',()=>{
    pass([...first,exit],/released 1/);
    const swap=[...first,seat(2,{slot:19,ankle:'100 10 5'}),
        'Tread reseat 2 leg 0 brace 1 old V(X=1, Z=20) new V(X=120, Z=55)'];
    pass([...swap,sole(2,'X=1, Z=20',0),exit]);
    fail([...swap,sole(2,'X=1, Z=24',0),exit],/loaded ankle f2 .*4\.00 cm/);
});
test('only simultaneous positive pressure from the next tick is a loaded crossing',()=>{
    const pair=[world(1),seat(1),seat(1,{leg:5}),crossing(1),skin(1,1),load(2),world(2),skin(2)];
    pass([...pair,load(2,{leg:5,n:0}),exit]);
    fail([...pair,load(2,{leg:5}),exit],/loaded intersection f1 legs 0\/5 triangles 627/);
    fail([...pair,load(2,{leg:5,id:99}),exit],/1 unpaired load/);
});
test('airborne collision and clearance checks do not require a seat',()=>{
    const air=[...first,world(3),crossing(3),skin(3,1)];
    pass([...air,sole(3,'Z=20',.28),exit]);
    fail([...air,sole(3,'Z=20',.29),exit],/folded airborne intersection f3 legs 0\/5/);
    fail([...first,'Skin intrusion 2 ankle depth 1.03',exit],/1 scenery intrusions/);
});
test('an intermediate wing crossing invalidates clear endpoint poses',()=>{
    const sample='Web sweep 2 faces 960 candidates 4 samples 955';
    pass([...first,sample,exit]);
    fail([...first,'Web transit 2 depth 1.144 phase 0.94 face 519 object StreetCylinder',sample,exit],/1 wing crossings between poses/);
});
test('a tyre envelope is a candidate, only real wheel face crossings fail',()=>{
    const near='Wheel proximity 2 rival layer 0 coach wheel 2 part 0 radius 33.2 cylinder vertex gap -1.02';
    pass([...first,near,exit]);
    fail([...first,near,'Wheel crossing 2 rival layer 0 coach wheel 2 part 0 faces 121 201',exit],
        /1 wheel crossings, first Wheel crossing 2 rival/);
});
test('incomplete coverage, malformed telemetry and an unfinished replay fail closed',()=>{
    fail([...first.slice(1,4),exit],/missing skin clearance records/);
    fail([world(1),seat(1),load(2),exit],/missing loaded triangle audit at f1/);
    fail([...first,sole(3,'Z=20',.9),exit],/missing airborne triangle audit at f3/);
    fail([...first,skin(3,1),exit],/incomplete skin audit f3/);
    fail([...first,seat(1),exit],/duplicate seat/);
    fail([...first,seat(2,{ankle:'nan 0 0'}),exit],/bad ankle/);
    fail([...first,load(3,{n:'nan'}),exit],/bad force/);
    fail([...first],/replay did not exit cleanly/);
});
test('joint travel between two clear poses can cross a solid rail',()=>{
    const rail='Joint chord 1 leg 0 joint foot through 4.65 surface EscapeLadder Set slot -1';
    fail([...first,rail,exit],/Joint chord 1/);
    fail([...first,rail.replace('4.65','nan'),exit],/bad travel record/);
    pass([...first,rail.replace('chord 1','chord -1'),exit]);
});
