# Retarget the 60 Hz 100STYLE takes and the 96 Hz Stride motion rig.
# Run in Blender 5.2 with the bundled BVH importer.
import bpy, sys, pathlib, base64, json
import numpy as np
from io_anim_bvh.import_bvh import read_bvh
from mathutils import Euler

def load(path):
    nodes, interval, count = read_bvh(bpy.context, str(path.resolve()))
    assert abs(60*interval-1)<.001
    positions={}
    rotations={}
    for name,b in nodes.items():
        local=np.array([list(Euler(f[3:],b.rot_order_str[::-1]).to_matrix()) for f in b.anim_data[1:]],float)
        if b.parent:
            parent=b.parent.name
            positions[name]=positions[parent]+rotations[parent]@np.array(b.rest_head_local)
            rotations[name]=rotations[parent]@local
        else:
            positions[name]=np.array([f[:3] for f in b.anim_data[1:]],float)
            rotations[name]=local
    # Each wrist has a terminal BVH site. Rotate its rest direction
    # with the wrist itself, independently of the elbow.
    for side in ('Left','Right'):
        wrist=side+'Wrist'
        positions[side+'Finger']=positions[wrist]+rotations[wrist]@np.array(nodes[wrist].rest_tail_local-nodes[wrist].rest_head_local)
    return positions

# The 100STYLE Dataset - Ian Mason. CC BY 4.0
# https://www.ianxmason.com/100style/  https://creativecommons.org/licenses/by/4.0/
# Adapted and retimed excerpts. Source frame zero is the first BVH sample.
# Touchdowns measured from toe speed and floor height. Second touchdown
# maps to half a cycle. Runtime interpolates with a periodic wrap.
takes=[
    ('Neutral_ID',511,603,695), ('Neutral_FW',579,619,659),
    ('Neutral_FW',1831,1875,1917), ('Neutral_FR',499,521,547),
    ('ShieldedLeft_ID',618,673,728),
]
count=48

def unit(v):
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1.e-6)

def bake(p,index,a,b,c):
    phase=np.arange(count)/count
    frames=np.interp(phase,[0,.5,1.],[a,b,c])
    idx=np.arange(len(p['Hips']))
    def sample(name):
        return np.array([np.interp(frames,idx,col) for col in p[name].T]).T
    up=np.array([0.,1.,0.])
    root=sample('Hips')
    shoulders=sample('RightShoulder')-sample('LeftShoulder')
    if index in (0,4):
        forward=unit(np.cross(up,shoulders.mean(axis=0)))
    else:
        f=p['Hips'][c]-p['Hips'][a]
        f[1]=0.
        forward=unit(f)
    right=np.cross(forward,up)
    assert right@shoulders.mean(axis=0)>23
    basis=np.stack([forward,right,up],axis=-1)
    def local(v): return v@basis
    def vector(start,end): return local(sample(end)-sample(start))
    # Preserve the measured phase difference between shoulders and
    # hips. Remove forward travel. The runtime capsule supplies it.
    displacement=local(root-(p['Hips'][a]+phase[:,None]*(p['Hips'][c]-p['Hips'][a])))
    shift=(displacement-displacement.mean(axis=0))/192.
    shift[:,2]+=(root[:,1].mean()-99.)/204.
    spine=vector('Hips','Neck')
    across=local(shoulders)
    chest=np.stack([np.arctan2(-spine[:,1],spine[:,2]),
                    np.arctan2(spine[:,0],spine[:,2]),
                    np.arctan2(-across[:,0],across[:,1])],axis=-1)
    tracks=[shift,chest]
    for side in ('Left','Right'):
        shoulder,elbow,wrist=(side+s for s in ('Shoulder','Elbow','Wrist'))
        hip,knee,ankle,toe=(side+s for s in ('Hip','Knee','Ankle','Toe'))
        upper=unit(vector(shoulder,elbow))
        forearm=unit(vector(elbow,wrist))
        pole=unit(vector(hip,knee))
        # Foot pitch reflects heel lift about the planted toe. Use
        # ankle height for clearance even when toe pitch is changing.
        foot=vector(ankle,toe)
        pitch=-np.arctan2(foot[:,2],np.linalg.norm(foot[:,:2],axis=1))-.49
        ankle_at=local(sample(ankle)-root)/209.
        ankle_at[:,2]=np.maximum(0,sample(ankle)[:,1]-11.65)/210.
        pole[:,2]=pitch
        tracks.extend([upper,forearm,ankle_at,pole])
    # Retiming, mirroring and the loop seam must affect each wrist
    # and its forearm together, including the two slower jogging arms.
    tracks.extend(unit(vector(s+'Wrist',s+'Finger')) for s in ('Left','Right'))
    # Use the same heel clock for hip yaw, hip tilt and the shoulder
    # line's elevation relative to the spine as in the running takes.
    # The stationary and protective takes do not drive a moving belt.
    joints=np.zeros((count,3))
    if index in (1,2,3):
        belt=unit(vector('LeftHip','RightHip'))
        joints[:,0]=np.arctan2(-belt[:,0],belt[:,1])
        joints[:,1]=np.arcsin(belt[:,2])
        joints[:,2]=np.arcsin(unit(across)[:,2])-chest[:,0]
    tracks.append(joints)
    motion=np.stack(tracks,axis=1)
    if index==3:
        # Remove the turn in the capture. Game steering already supplies
        # yaw and lean. Pair each take with its opposite half stride to
        # preserve the two impacts while reducing the one-sided lunge.
        motion[:,1,2]-=motion[:,1,2].mean()
        motion[:,12,0]-=motion[:,12,0].mean()
        alternate=np.roll(motion[:,[0,1,6,7,8,9,2,3,4,5,11,10,12]],count//2,axis=0)
        alternate[:,0,1]*=-1
        alternate[:,1,[0,2]]*=-1
        alternate[:,2:12,1]*=-1
        alternate[:,12]*=-1
        motion=.64*motion+.36*alternate
        chest=motion[:,1]
        chest[:,1]=np.radians(14.)+.40*(chest[:,1]-np.radians(14.))
        # Distribute residual seam drift across the whole step. Keep
        # the original directions and restore unit vectors after filtering.
        motion[:,1,::2]-=(phase[:,None]-.5)*(motion[-1,1,::2]-motion[0,1,::2])
        motion[:,12]-=(phase[:,None]-.5)*(motion[-1,12]-motion[0,12])
    # Distribute seam error over the blend on either side of the
    # measured heel strike. The two sides retain their own performance.
    for _ in range(2):
        motion=(np.roll(motion,1,axis=0)+motion*2+np.roll(motion,-1,axis=0))*.25
    for j in (2,3,6,7,10,11):
        arm=motion[:,j]
        for _ in range(3):
            arm=(np.roll(arm,1,axis=0)+arm*2+np.roll(arm,-1,axis=0))*.25
        motion[:,j]=unit(arm)
    assert np.isfinite(motion).all() and motion.shape==(count,13,3)
    print(takes[index][0], 'frames',a,c,'step length cm',round(float((p['Hips'][c]-p['Hips'][a])@forward/2),1),
          'sway cm',round(float(np.ptp(shift[:,1])*176),1),'foot cm',np.round(motion[::8,4,0]*176,1).tolist())
    timing=np.zeros((count,2,3))
    timing[:,0,0]=motion[:,12,0]
    timing[:,1,1]=motion[:,12,1]
    timing[:,1,0]=motion[:,12,2]
    return np.concatenate([motion[:,:10],timing,motion[:,10:12]],axis=1).astype('<f4')

def stride_pose(data,key):
    # Jake's Stride, 26beb5d. Sample the stored solved skeleton.
    # Root travel is separate and comes from the game simulation.
    clip=next(c for c in data['clips'] if c['extras']['key']==key)
    info=clip['extras']
    count=len(info['travel'])
    raw=np.frombuffer(base64.b64decode(data['floats']),dtype='<f4')
    channels={n:raw[a:b].reshape(count,-1).astype(float) for n,a,b in clip['tracks']}
    xyz,rot={},{}
    def solve(name,parent):
        bone=next(b for b in data['bones'] if b['name']==name)
        offset=channels.get(name+'.position',np.array(bone['translation']))
        q=channels[name+'.quaternion']
        q/=np.linalg.norm(q,axis=1,keepdims=True)
        x,y,z,w=q.T
        matrix=np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                         2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                         2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(count,3,3)
        if parent:
            xyz[name]=xyz[parent]+rot[parent]@offset
            rot[name]=rot[parent]@matrix
        else:
            xyz[name]=offset
            rot[name]=matrix
        for child in bone['children']: solve(child,name)
    solve('Hips',None)
    for i,(bone,marker) in enumerate(data['extras']['soleMarkers']):
        xyz['sole'+str(i)]=xyz[bone]+rot[bone]@marker
    # Local +Y follows the hand from the carpus to the knuckles.
    for side in ('Left','Right'):
        xyz[side+'Finger']=xyz[side+'Hand']+rot[side+'Hand']@np.array([.0,.11,.0])
    # Head bind is unrotated. Its +Z axis looks forward.
    xyz['Gaze']=rot['Head'][:,:,2]
    return xyz,info

def locomotion(data,key):
    p,meta=stride_pose(data,key)
    n=len(p['Hips'])-1
    # Match the heel clock in the walk and jog. Run starts on the
    # opposite foot, Sprint begins with a forefoot strike.
    first=next(a for foot,a,_,_ in meta['contacts'] if foot=='L')
    phase=np.arange(count)/count
    start_take=key in ('Launch','PushOff')
    if start_take:
        # The turn out of a crouch has already loaded the left foot.
        # Start when the rear heel lifts and align the next heel
        # strike with the game's half stride. This take never loops.
        contacts=meta['contacts']
        start=next(a for s,a,b,part in contacts if s=='R' and part=='toe')
        release=next(b for s,a,b,part in contacts if s=='R' and part=='tip')
        land=next(a for s,a,b,part in contacts if s=='R' and part=='heel')
        assert start<release<land<n
        t=np.interp(phase,[0.,.08,.5,1.],[start,release,land,n])
    else:
        assert first*2==n
        t=(first+phase*n)%n
    def sample(name):
        return np.stack([np.interp(t,np.arange(n+1),col) for col in p[name].T],axis=1)
    # The turning start includes a world heading. Use the local motion
    # once. The street controller supplies the actual direction.
    azimuth=np.interp(t,np.arange(n+1),meta['heading'])
    c,s=np.cos(azimuth),np.sin(azimuth)
    def ue(v):
        x,y=v[:,2],-v[:,0]
        return np.stack([c*x-s*y,s*x+c*y,v[:,1]],axis=1)
    def line(a,b):
        return ue(sample(b)-sample(a))
    def yaw(v):
        return np.arctan2(-v[:,0],v[:,1])
    hips=(sample('LeftUpLeg')+sample('RightUpLeg'))*.5
    # Match the two joint spans used by FPedestrian::FitLeg.
    reach=np.hypot(.215,.027)+(.265-.052)
    scale=reach/np.mean(np.linalg.norm(line('RightUpLeg','RightLeg'),axis=1)
                       +np.linalg.norm(line('RightLeg','RightFoot'),axis=1))
    # Scale the filmed ankle arc and hip height to the in-game thigh
    # and shin. Remove only the horizontal origin from the root path.
    rest=next(i for s,i,_,part in meta['contacts'] if s=='R' and part=='whole')
    ankle_y=p['RightFoot'][rest,1]
    shift=ue(hips-hips.mean(axis=0))*scale
    shift[:,2]=(hips[:,1]-ankle_y)*scale+.052-.48
    # The spine passes through the middle of the two sockets. An
    # elevated shoulder does not tilt the whole spine by that angle.
    # Invert the game's yaw(Z), roll(X), pitch(Y) composition.
    across=unit(line('LeftArm','RightArm'))
    turn=yaw(across)
    spine=unit(ue((sample('LeftArm')+sample('RightArm'))*.5-hips))
    forward=spine[:,0]*np.cos(turn)+spine[:,1]*np.sin(turn)
    side=spine[:,1]*np.cos(turn)-spine[:,0]*np.sin(turn)
    roll=np.arctan2(-side,spine[:,2])
    chest=np.stack([roll,np.arcsin(forward),turn],axis=1)
    tracks=[shift,chest]
    for side,i in [('Left',0),('Right',3)]:
        upper=unit(line(side+'Arm',side+'ForeArm'))
        fore=unit(line(side+'ForeArm',side+'Hand'))
        knee=unit(line(side+'UpLeg',side+'Leg'))
        foot=sample(side+'Foot')
        ankle=ue(foot-hips)*scale
        ankle[:,0]+=shift[:,0]
        ankle[:,2]=np.maximum(0,(foot[:,1]-ankle_y)*scale)
        sole=line('sole'+str(i),'sole'+str(i+2))
        knee[:,2]=np.arctan2(-sole[:,2],sole[:,0])
        tracks.extend([upper,fore,ankle,knee])
    pelvis=line('LeftUpLeg','RightUpLeg')
    if start_take:
        # The right toe remains planted into the first eighth of the
        # opening step. The left releases at or after right heel strike.
        right_off=max(b for s,a,b,part in contacts if s=='R' and a>=land)
        left_off=max(b for s,a,b,part in contacts if s=='L' and b>a)
        assert left_off==land+(3 if key=='PushOff' else 0) and right_off<n
        last=.5*(right_off-land)/(n-land)
        # On the turning take the trailing toe stays down for three
        # more source samples after the other heel arrives.
        overlap=.5*(left_off-land)/(n-land)
        support=np.interp(phase,[.08,.24,.50,.73],[.58,.50+overlap,.50+overlap,last])
    else:
        end=max(b for side,a,b,_ in meta['contacts'] if side=='L' and b>a)
        support=np.full(count,(end-first)/n)
    # For the non-looping start use travel, in standing heights.
    # This first short push is much shorter than a cruising step.
    measure=np.full(count,n/meta['rate'])
    if start_take:
        travel=np.array(meta['travel'])
        distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(travel,axis=0),axis=1))]
        measure=(np.interp(t,np.arange(n+1),distance)-distance[start])*scale
        assert np.all(np.diff(measure)>0.) and .13<measure[count//2]<.22
    timing=np.stack([yaw(pelvis),measure,support],axis=1)
    tracks.append(timing)
    # Shoulder elevation relative to the spine, hip drop and the
    # observed forward angle between shoulder centre and skull.
    neck=ue(sample('Head')-(sample('RightArm')+sample('LeftArm'))*.5)
    tracks.append(np.stack([np.arcsin(across[:,2])-roll,
                            np.arcsin(unit(pelvis)[:,2]),
                            np.arctan2(neck[:,0],neck[:,2])],axis=1))
    for side in ('Left','Right'):
        tracks.append(unit(line(side+'Hand',side+'Finger')))
    result=np.stack(tracks,axis=1)
    assert np.isfinite(result).all() and result.shape==(count,14,3)
    print(key,'cycle',n/meta['rate'],'stance',support[0],'peak ankle lift cm',result[:,4,2].max()*176)
    pitch=None
    if start_take:
        gaze=ue(sample('Gaze'))
        pitch=np.arctan2(-gaze[:,2],np.linalg.norm(gaze[:,:2],axis=1)).astype('<f4')
        assert pitch.shape==(count,) and np.isfinite(pitch).all()
    return result.astype('<f4'),pitch


src=pathlib.Path(sys.argv[sys.argv.index('--')+1])
out=pathlib.Path(__file__).resolve().parents[1]/'Content/Anatomy/People.gait'
cache={}
clips=[]
for i,(name,a,b,c) in enumerate(takes):
    if name not in cache: cache[name]=load(src/(name+'.bvh'))
    clips.append(bake(cache[name],i,a,b,c))
driver=pathlib.Path(sys.argv[sys.argv.index('--')+2])
data=json.loads(driver.read_text(encoding='utf-8'))
starts=[]
for key in ('Run','Sprint','Launch','PushOff'):
    track,pitch=locomotion(data,key)
    clips.append(track)
    if pitch is not None: starts.append(pitch)
assert len(starts)==2
for i,take in enumerate(clips):
    for elbow,hand in ((3,12),(7,13)):
        bend=np.degrees(np.arccos(np.clip(np.sum(unit(take[:,elbow])*take[:,hand],axis=1),-1,1)))
        print('Wrist',i,hand,np.round(np.percentile(bend,[0,50,100]),1))
        assert np.isfinite(bend).all() and np.allclose(np.linalg.norm(take[:,hand],axis=1),1.)
poses=b''.join(clip.tobytes() for clip in clips)
if '--verify-poses' in sys.argv:
    if out.read_bytes()[8:8+len(poses)]!=poses:
        raise ValueError('Existing pose channels differ. Keeping the original gait.')
    print('Identical pose bytes:',len(poses))
out.write_bytes(b'Gait09\0\0'+poses+b''.join(pitch.tobytes() for pitch in starts))
