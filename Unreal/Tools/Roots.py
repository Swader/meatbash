"""Bind the moving appendages to closed edge loops on the original sculpt."""
import math
import struct
from pathlib import Path
from collections import defaultdict, Counter
from math import cos, sin, pi
from struct import pack
import numpy as np

def bind(mesh):
    data=mesh.read_bytes()
    _,nv,ni=struct.unpack_from('<iii',data)
    assert len(data)==12+40*nv+4*ni
    xyz=np.ndarray((nv,3),'<f4',data,12,(40,4)).astype(float)
    # The renderer splits positions at UV seams. Adjacency must not.
    p,orig,weld=np.unique(xyz,axis=0,return_index=True,return_inverse=True)
    faces=weld.ravel()[np.frombuffer(data,'<i4',ni,12+40*nv)].reshape((-1,3))
    edges=defaultdict(list)
    for k,(a,b,c) in enumerate(faces):
        for x,y in ((a,b),(b,c),(c,a)):
            edges[min(x,y),max(x,y)].append(k)
    around=[[] for _ in faces]
    for pair in edges.values():
        if len(pair)==2:
            a,b=pair
            around[a].append(b)
            around[b].append(a)
    def connected(start,eligible):
        result={start}
        todo=[start]
        while todo:
            for n in around[todo.pop()]:
                if n not in result and n in eligible:
                    result.add(n)
                    todo.append(n)
        return result
    todo=set(range(len(faces)))
    shells=[]
    while todo:
        shell=connected(next(iter(todo)),todo)
        shells.append(shell)
        todo-=shell
    main=max(shells,key=len)
    # Aim in the standing pose, then bind the selected rim once.
    if mesh.stem=='maw':
        t=.667
        p=(p-[0,0,1])@np.array([[cos(t),0,sin(t)],[0,1,0],[-sin(t),0,cos(t)]])+[0,0,1]
    centers=p[faces].mean(axis=1)
    occupied=set()
    rings=[]
    def socket(axis,z,radius):
        axis=np.array(axis)
        target=axis+[0,0,z]
        dist=np.linalg.norm(centers-target,axis=1)
        seed=min(main,key=dist.__getitem__)
        distance=np.linalg.norm(centers-centers[seed],axis=1)
        for size in np.linspace(radius,radius*.58,16):
            disk=connected(seed,set(np.where(distance<size)[0]))
            # Fill enclosed folds. A socket must leave exactly one boundary.
            remaining=main-disk
            outside=connected(next(iter(remaining)),remaining)
            if len(outside)<len(main)*.85: continue
            disk=main-outside
            inner=Counter()
            for a,b,c in faces[sorted(disk)]:
                inner.update([(a,b),(b,c),(c,a)])
            boundary=[(a,b) for a,b in inner if (b,a) not in inner]
            if len(boundary)<10: continue
            if any(len(edges[min(a,b),max(a,b)])!=2 for a,b in boundary):continue
            nxt=dict(boundary)
            if len(nxt)!=len(boundary):continue
            rim=[min(nxt)]
            while rim[-1] in nxt:
                rim.append(nxt.pop(rim[-1]))
            if nxt or rim.pop()!=rim[0]:continue
            vertices=set(faces[list(disk)].ravel())
            if vertices&occupied:continue
            center=p[rim].mean(axis=0)
            rel=p[rim]-center
            n=np.cross(rel,np.roll(rel,-1,axis=0)).sum(axis=0)
            if n@axis<0:rim.reverse()
            rim=np.roll(rim,-np.argmax(p[rim,2]))
            occupied.update(vertices)
            rings.append((sorted(disk),orig[rim]))
            print(mesh.stem,len(rings),len(disk),len(rim),center.round(2),'radius', round(size,3))
            return
        raise RuntimeError(f'No continuous socket near {target} on {mesh.stem}')
    socket([1,0,0],1.16,.33 if mesh.stem in ('brute','ochre') else .245)
    if mesh.stem in ('maw','strider'):
        for i in range(6):
            a=pi/6+i*pi/3
            socket([cos(a),sin(a),0],.92 if mesh.stem=='maw' else 1.03,.22)
    result=bytearray(pack('<iii',nv,ni,len(rings)))
    for disk,rim in rings:
        for array in (disk,rim):
            result.extend(pack('<i',len(array)))
            result.extend(np.array(array,dtype='<i4').tobytes())
    mesh.with_suffix('.roots').write_bytes(result)

if __name__=='__main__':
    folder=Path(__file__).resolve().parents[1]/'Content'/'Anatomy'
    for name in ['brute','ochre','maw','strider']:
        bind(folder/(name+'.mesh'))
