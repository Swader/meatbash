// Original rolling thunder. Pressure fronts from several segments of a
// lightning channel arrive at different times, followed by building echoes.
import {writeFileSync} from "node:fs"
let state=54145
function random(){
    state=(Math.imul(state,1664525)+1013904223)>>>0
    return state/4294967296
}
const hz=48000, count=hz*6
const wave=new Float64Array(count)
function channel(at,gain,length,frequency,attack,roll){
    let low=0, mid=0, dc=0
    const base=Math.floor(at*hz)
    for(let i=base;i<count;i++){
        const t=(i-base)/hz
        const rate=1-Math.exp(-2*Math.PI*frequency/(hz*(1+roll*t)))
        const noise=random()*2-1
        low+=(noise-low)*rate
        mid+=(low-mid)*Math.min(1,rate*2.7)
        dc+=(mid-dc)*.0032
        const envelope=(1-Math.exp(-t/attack))*Math.exp(-t/length)
        wave[i]+=(mid-dc)*gain*envelope
    }
}
for(const [time,gain] of [[0,1],[.044,.54],[.17,.73],[.32,.32],[.55,.29],[.86,.19],[1.37,.13]]){
    channel(time,gain*.18,.12,3800,.002,11)
    channel(time,gain*.67,.38,554,.009,3.)
    channel(time,gain*2.46,.65,162,.023,.8)
}
for(let i=0;i<64;i++){
    const offset=random()**1.5*2.9
    channel(offset,.77/(1+offset),.62+random()*1.34,61+random()*90,.04+random()*.2,.36)
}
const bytes=Buffer.alloc(44+count*2)
bytes.write("RIFF");bytes.writeUInt32LE(bytes.length-8,4)
bytes.write("WAVEfmt ",8);bytes.writeUInt32LE(16,16)
bytes.writeUInt16LE(1,20);bytes.writeUInt16LE(1,22)
bytes.writeUInt32LE(hz,24);bytes.writeUInt32LE(hz*2,28)
bytes.writeUInt16LE(2,32);bytes.writeUInt16LE(16,34)
bytes.write("data",36);bytes.writeUInt32LE(count*2,40)
let peak=0
for(let i=0;i<count;i++){
    wave[i]=Math.tanh(wave[i]*1.73)*Math.min(1,(count-i)/hz)
    peak=Math.max(peak,Math.abs(wave[i]))
}
for(let i=0;i<count;i++)
    bytes.writeInt16LE(Math.round(29300*wave[i]/peak),44+i*2)
writeFileSync(new URL("../Saved/Bake/Thunder.wav",import.meta.url),bytes)
