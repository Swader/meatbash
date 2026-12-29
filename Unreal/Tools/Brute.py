"""Bind a sculpt to four pads or six active tendon roots."""
from pathlib import Path
from struct import pack
from math import pi, atan2
import bpy
import sys
from mathutils import Matrix, Vector

name = sys.argv[sys.argv.index('--')+1]
if name not in ("Brute","Ochre","Maw","Strider"):
    raise ValueError("Select Brute, Ochre, Maw or Strider")
tendons = name in ("Maw","Strider")
slug = name.lower()
root = Path(__file__).resolve().parents[1]
src = root / 'SourceArt'
dest = root / 'Content' / 'Anatomy'
bake = root / 'Saved' / 'Bake'
bpy.ops.wm.read_factory_settings(use_empty=True)
if name == 'Strider':
    import runpy
    runpy.run_path(str(root/'Tools'/'Strider.py'))['sculpt'](bake)
else:
    bpy.ops.import_scene.gltf(filepath=str(src / (name+'.glb')))
objects = [o for o in bpy.context.scene.objects if o.type == 'MESH']
print('Input', [(o.name,len(o.data.vertices)) for o in objects])
print('Maps', [(i.name,tuple(i.size),i.colorspace_settings.name) for i in bpy.data.images])
if len(objects) != 1:
    raise ValueError('Check the exported sculpt before combining meshes')
body = objects[0]
body.parent = None
bpy.context.view_layer.objects.active = body
body.select_set(True)
bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
if name != 'Strider':
    # glTF nodes can use quaternion rotation mode. Bake a rotation into
    # the geometry directly so the export and the skin weights agree.
    rotation=Matrix.Rotation(pi/2,4,'Z')
    if name == 'Maw':
        rotation=Matrix.Rotation(-1.32,4,'Y') @ rotation
    body.data.transform(rotation)
    body.data.update()
    bpy.context.view_layer.update()
bounds = [Vector(v) for v in body.bound_box]
lo = Vector([min(v[i] for v in bounds) for i in range(3)])
hi = Vector([max(v[i] for v in bounds) for i in range(3)])
print('Bounds',lo,hi)
center=(hi+lo)/2
center.z=lo.z
scale=2.06/(hi.z-lo.z)
for v in body.data.vertices:
    v.co = (v.co-center)*scale
    if tendons:
        v.co.x *= 2.43/((hi.x-lo.x)*scale)
        v.co.y *= 2.17/((hi.y-lo.y)*scale)
body.data.update()
if name!='Strider':
    # glTF stores separate vertices on the two sides of each UV seam.
    # Join their geometry before simplifying so both sides keep the same
    # edge sequence. Blender keeps UVs on the individual face corners.
    weld=body.modifiers.new('Continuous mantle','WELD')
    weld.merge_threshold=.000002
    bpy.ops.object.modifier_apply(modifier=weld.name)
    print('Joined shell',len(body.data.vertices),'vertices',flush=True)
body.data.calc_loop_triangles()
count=len(body.data.loop_triangles)
if count>49000:
    mod=body.modifiers.new('Playable silhouette','DECIMATE')
    mod.ratio=49000/count
    mod.use_collapse_triangulate=True
    bpy.ops.object.modifier_apply(modifier=mod.name)
mesh=body.data
mesh.calc_loop_triangles()
uv=mesh.uv_layers.active.data
if len(mesh.materials)!=1:
    raise ValueError('Expected one texture atlas')
graph=mesh.materials[0].node_tree
bsdf=next(n for n in graph.nodes if n.type=='BSDF_PRINCIPLED')
def find_image(socket):
    for link in socket.links:
        n=link.from_node
        if n.type=='TEX_IMAGE':
            return n.image
        for pin in n.inputs:
            if pin.is_linked:
                img=find_image(pin)
                if img:
                    return img

albedo=find_image(bsdf.inputs['Base Color'])
if not albedo:
    raise ValueError('Missing albedo')
albedo.file_format='PNG'
albedo.save(filepath=str(bake/(slug+'.png')))
normal=find_image(bsdf.inputs['Normal'])
if normal:
    normal.file_format='PNG'
    normal.save(filepath=str(bake/(slug+'_n.png')))

def smooth(z):
    t=max(0,min(1,z))
    return t*t*(3-2*t)

def fit_fan(points,triangles):
    import numpy as np
    v=np.asarray(points,dtype=np.float64)
    f=np.asarray(triangles,dtype=np.int32)
    # Draw the shoulder upward into the ridge along rays from the rib
    # cage. Fold depth changes without pulling vertices across seams.
    x,y,z=v.T
    def ramp(x):
        a=np.clip(x,0,1)
        return a*a*(3.-2.*a)
    gate=ramp((z-1.10)/.51)*ramp((x+.86)/.56)*ramp((1.13-x)/.37)
    gate*=ramp((np.linalg.norm(v-np.array([.98,.09,1.23]),axis=1)-.348)/.225)
    centre=np.array([.162,0.,.967])
    d=v-centre
    r=np.linalg.norm(d/[1.126,.809,.931],axis=1)
    u=d/np.maximum(r,1.e-6)[:,None]
    along,across,up=u.T
    bank=across-.032*np.sin(along*4.6-.81)
    side=np.sqrt(.0003+bank**2)
    blade=side-.19*along-.066*np.sin(4.5*along+2.*across)
    crease=.034*np.exp(-(bank/.073)**2)+.052*np.exp(-((blade-.267)/.065)**2)
    crease+=.032*np.exp(-((blade-.461)/.067)**2)
    lift=.016*np.sin(8.*along-9.*across)+.014*np.cos(23.*along-2.7*side)
    # Two scapular heads, staggered across the central tendon.
    shoulder=.049*np.exp(-((blade-.33)/.165)**2)
    shoulder-=.051*np.exp(-((bank+.023)/.237)**2)
    delta=.9915-r+lift-crease+shoulder
    moved=v+u*(.78*gate*delta)[:,None]
    # Preserve the signed area of the thin folds. A vertex at the end
    # of a narrow crease can otherwise cross the opposite edge.
    a,b,c=v[f].transpose(1,0,2)
    normals=np.cross(b-a,c-a)
    area=np.linalg.norm(normals,axis=1)
    normals/=area[:,None]
    for _ in range(32):
        a,b,c=moved[f].transpose(1,0,2)
        projected=(np.cross(b-a,c-a)*normals).sum(axis=1)
        bad=np.flatnonzero(projected<.117*area)
        if not len(bad): break
        for k in bad:
            tri=f[k]
            pos=moved[tri]
            edges=np.roll(pos,-1,axis=0)-np.roll(pos,1,axis=0)
            gradient=np.cross(edges,normals[k])
            need=.16*area[k]-np.dot(np.cross(pos[1]-pos[0],pos[2]-pos[0]),normals[k])
            if need>0.:
                moved[tri]+=gradient*(need/np.sum(gradient**2))
    else: raise ValueError('Fold in dorsal triangles')
    def volume(p):
        a,b,c=p[f].transpose(1,0,2)
        return (np.cross(b-a,c-a)*a).sum()/6.
    ratio=volume(moved)/volume(v)
    print('Sculpt volume ratio',ratio)
    if abs(ratio-1.)>.005:
        raise ValueError('Dorsal muscle volume changed')
    return moved

def quadrant(p):
    return (2 if p.x<0 else 0)+(1 if p.y>0 else 0)

if not tendons:
    feet=[]
    for i in range(4):
        points=[v.co.copy() for v in mesh.vertices if v.co.z<.17 and quadrant(v.co)==i]
        if not points:
            raise ValueError('Inspect sculpt stance before rigging')
        feet.append(sum(points,Vector())/len(points))
    print('Contact pads',feet)
    # Flood each foot along the connected sculpt. The underside of the
    # belly can sit beside a shin at the very same height. A vertical
    # gradient alone makes the gut follow an advancing foot.
    import heapq
    from mathutils.kdtree import KDTree
    coords=[v.co.copy() for v in mesh.vertices]
    edges=[[] for p in coords]
    for e in mesh.edges:
        a,b=e.vertices
        span=(coords[a]-coords[b]).length
        edges[a].append((b,span))
        edges[b].append((a,span))
    path=[(float('inf'),-1)]*len(coords)
    frontier=[]
    for j,p in enumerate(coords):
        if p.z<.15:
            path[j]=(0.,quadrant(p))
            heapq.heappush(frontier,(*path[j],j))
    while frontier:
        distance,leg,j=heapq.heappop(frontier)
        if path[j]!=(distance,leg):
            continue
        for to,length in edges[j]:
            reach=distance+length
            if reach<path[to][0]:
                path[to]=(reach,leg)
                heapq.heappush(frontier,(reach,leg,to))
    # Small disconnected details inherit the closest connected surface.
    connected=KDTree(len(coords))
    for j,p in enumerate(coords):
        if path[j][1]>=0:
            connected.insert(p,j)
    connected.balance()
    for j,p in enumerate(coords):
        if path[j][1]<0:
            _,near,gap=connected.find(p)
            travel,leg=path[near]
            path[j]=(travel+gap,leg)


    # The rear shank of the Brute narrows to a thin tendon just above
    # the sole. Carry the calf down each side of the tendon, leaving
    # the heel, toe contacts and the forward crease intact.
    if name=='Brute':
        from math import exp
        for leg in (2,3):
            strip=[j for j,(reach,k) in enumerate(path) if k==leg and reach<.62 and .11<coords[j].z<.56]
            rings=[]
            for row in range(10):
                height=.10+.055*row
                weights=[exp(-((coords[j].z-height)/.071)**2) for j in strip]
                axis=sum((coords[j]*w for j,w in zip(strip,weights)),Vector())/sum(weights)
                rings.append(axis)
            for j in strip:
                p=coords[j]
                u=(p.z-.10)/.055
                axis=rings[int(u)].lerp(rings[int(u)+1],u-int(u))
                away=p-axis
                away.z=0.
                away.normalize()
                band=exp(-((p.z-.31)/.107)**2)
                taper=max(0.,min(1.,(p.z-.115)/.081,(.531-p.z)/.086))
                mesh.vertices[j].co+=away*((.052-.017*away.x)*band*taper)
        surface=fit_fan([tuple(v.co) for v in mesh.vertices],
                        [tuple(t.vertices) for t in mesh.loop_triangles])
        for v,p in zip(mesh.vertices,surface):
            v.co=p
        mesh.update()
        mesh.calc_loop_triangles()

def influences(p,vertex):
    if tendons:
        # Attach the flanks to the two neighbouring tendon roots.
        # Blend into the upper tissue without a rigid boundary.
        azimuth = (atan2(p.y,p.x)-pi/6) * (3/pi) % 6
        first = int(azimuth)
        second = (first+1)%6
        lean = smooth(azimuth-first)
        socket = smooth((p.xy.length-.23)/.69)*(1-smooth((p.z-1.11)/.66))
        collar = (1-socket)*.41*(1-smooth((p.z-1.31)/.58))
        return (first+1,second+1,first+7,0),(socket*(1-lean),socket*lean,collar,1-socket-collar)
    # Blend each diagonal from the planted pad through the elbow into the mantle.
    reach,i=path[vertex]
    chest=max(smooth((p.z-.77)/.44),smooth((reach-.69)/.55))
    if chest>=1:
        return (0,0,0,0),(0,0,0,1)
    pad=1-smooth((p.z-.145)/.225)
    upper=smooth((p.z-.41)/.47)
    muscle=(1-pad)*(1-chest)
    return (i*3+3,i*3+2,i*3+1,0),(pad*(1-chest),muscle*(1-upper),muscle*upper,chest)

if tendons:
    regions=[f'{zone}.{i}' for zone in ['Socket','Collar'] for i in range(6)]
else:
    regions=[f'{zone}.{foot}' for foot in ['FL','FR','HL','HR'] for zone in ['Shoulder','Elbow','Pad']]
groups=[body.vertex_groups.new(name=n) for n in ['Mantle']+regions]
bindings=[]
for v in mesh.vertices:
    ids,weights=influences(v.co,v.index)
    for idx,w in zip(ids,weights):
        if w>0:
            groups[idx].add([v.index],w,'REPLACE')
    ints=[round(w*255) for w in weights]
    ints[ints.index(max(ints))]+=255-sum(ints)
    bindings.append((*ids,*ints))

unique={}
vertices=bytearray()
indices=bytearray()
for tri in mesh.loop_triangles:
    for loop in tri.loops:
        idx=mesh.loops[loop].vertex_index
        v=mesh.vertices[idx]
        u,t=uv[loop].uv
        key=(idx,u,t)
        if key not in unique:
            unique[key]=len(unique)
            vertices.extend(pack('<8f8B',*v.co,*v.normal,u,1-t,*bindings[idx]))
        indices.extend(pack('<I',unique[key]))
print('Rigged',len(unique),'vertices',len(indices)//12,'triangles')
bpy.ops.wm.save_as_mainfile(filepath=str(src/(name+'.blend')),compress=True)
(dest/(slug+'.mesh')).write_bytes(pack('<iii',0,len(unique),len(indices)//4)+vertices+indices)
