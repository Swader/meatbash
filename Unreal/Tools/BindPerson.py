"""Fit a reduced private pedestrian sculpt onto the game skeleton."""
from pathlib import Path
import struct
import sys
import numpy as np

def smooth(a,b,z):
    k=np.clip((z-a)/(b-a),0.,1.)
    return k*k*(3.-2.*k)

def fit_outfit(p,n,commuter):
    if commuter:
        p[:,1]-=.009
    x,y,z=p.copy().T
    # The elbow is further out than the hips in the A pose. Rotate the
    # whole sleeve from the shoulder before the runtime fits the wrist.
    dist=np.abs(y)
    if commuter:
        edge=np.interp(z,[.38,.47,.525,.58,.626,.66,.72,.78],
                        [.186,.163,.137,.118,.107,.099,.085,.081])
        blend=np.interp(z,[.53,.61,.697,.79],[.022,.012,.038,.06])
        angle,pivot,shoulder=.408,.155,.613
        ends=smooth(.336,.378,z)*smooth(.82,.748,z)
    else:
        edge=np.interp(z,[.42,.51,.575,.62,.65,.71,.777,.82],
                        [.195,.184,.161,.143,.126,.118,.092,.09])
        blend=np.interp(z,[.52,.62,.694,.80],[.021,.018,.043,.059])
        angle,pivot,shoulder=.343,.112,.78
        ends=smooth(.417,.445,z)*smooth(.85,.777,z)
    arm=smooth(edge-blend,edge+blend,dist)*ends
    fore=smooth(.691,.596,z)
    leg=(1.-arm)*smooth(.566,.407,z)
    shin=smooth(.307,.224,z)
    neck=smooth(.771,.829,z) if commuter else smooth(.792,.863,z)
    weights=np.zeros((len(p),10))
    for k,s in enumerate((-1,1)):
        side=smooth(-.015,.015,s*y)
        limb=arm*side
        weights[:,1+4*k:5+4*k]=np.stack([side*leg*(1.-shin),side*leg*shin,
                                           limb*(1.-fore),limb*fore],axis=1)
        turn=-s*angle*limb
        if commuter:
            # The sleeve nearly touches the ribs above the elbow.
            # Adduct the forearm below the narrow armpit.
            turn*=smooth(.63,.554,z)
        c,sn=np.cos(turn),np.sin(turn)
        for pos,ay,az in ((p,pivot*s,shoulder),(n,0.,0.)):
            u,v=pos[:,1]-ay,pos[:,2]-az
            pos[:,1]=ay+c*u-sn*v
            pos[:,2]=az+sn*u+c*v
    weights[:,9]=neck
    weights[:,0]=np.maximum(0,1.-weights.sum(axis=1))
    # The scan stands with one boot 8 cm ahead and the toes
    # pointing out 27 degrees. Centre each sole on its ankle before
    # measuring the rolling radius, tapering the turn into the calf.
    for s in (-1,1):
        m=(s*y>0.)&(z<.39)
        boot=m&(z<.041)
        ax=np.linalg.eigh(np.cov(p[boot,:2].T))[1][:,1]
        turn=(s*.072-np.arctan(ax[1]/ax[0]))*smooth(.218,.059,z[m])
        c,sn=np.cos(turn),np.sin(turn)
        mid=.5*(p[boot].min(0)+p[boot].max(0))
        centre=np.array([.029,s*.091,0.])
        off=centre-mid
        off[2]=-p[boot,2].min()
        knee=np.array([.026,-.010,0.]) if s<0 else np.array([-.005,-.014,0.])
        if commuter:
            knee=np.array([.002,-.009*s,0.])
        lift=smooth(.28 if commuter else .241,.07,z[m])[:,None]
        shift=(off*lift+knee*(1.-lift))*smooth(.39,.255,z[m])[:,None]
        for points,origin in ((p,mid),(n,np.zeros(3))):
            a,b=(points[m,:2]-origin[:2]).T
            points[m,0]=origin[0]+c*a-sn*b
            points[m,1]=origin[1]+sn*a+c*b
        p[m]+=shift
    return weights

def bind(name):
    folder=Path(__file__).resolve().parents[1]
    src=np.load(folder/'Saved'/'Bake'/(name+'.npz'))
    p,n,uv,ids,tri=(src[k] for k in ('p','n','uv','ids','tri'))
    original=p.copy()
    weights=fit_outfit(p,n,{'FieldJacket':False,'Commuter':True}[name])
    joints=np.argsort(-weights,axis=1)[:,:4]
    w=np.take_along_axis(weights,joints,axis=1)
    w=np.rint(w*255./w.sum(axis=1,keepdims=True)).astype(np.int32)
    w[:,0]+=255-w.sum(axis=1)
    assert w.min()>=0 and w.max()<=255 and np.all(w.sum(axis=1)==255)
    # Share positions across UV boundaries but emit a separate tangent
    # for each atlas corner, just as on the articulated monster sculpts.
    _,first,which=np.unique(np.column_stack((ids,uv)),axis=0,return_index=True,return_inverse=True)
    source=ids[first]
    corners=which.ravel()[tri].astype('<i4')
    assert np.isfinite(p).all() and np.isfinite(n).all() and np.isfinite(uv).all()
    def areas(x):
        a,b,c=x[ids[tri]].transpose(1,0,2)
        return np.cross(b-a,c-a)
    before,after=areas(original),areas(p)
    flipped=((before*after).sum(axis=1)<0)
    print('Inversions',flipped.sum(),'of',len(tri))
    if flipped.any(): raise ValueError('Fold in a rest-pose triangle')
    data=np.empty(len(first),dtype=[('frame','<f4',(8,)),('joint','u1',(4,)),('weight','u1',(4,))])
    data['frame']=np.column_stack((p[source],n[source],uv[first]))
    data['joint']=joints[source]
    data['weight']=w[source]
    out=folder/'Content'/'Anatomy'/(name.lower()+'.mesh')
    out.write_bytes(struct.pack('<iii',0,len(data),corners.size)+data.tobytes()+corners.tobytes())
    print(name,len(data),'vertices',len(tri),'triangles',np.count_nonzero(p[:,2]>.843),'head vertices')

if __name__=='__main__':
    bind(sys.argv[1])

