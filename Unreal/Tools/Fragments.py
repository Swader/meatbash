"""Original stone, fired clay and glass meshes. Dimensions in metres, origin at centre."""
from pathlib import Path
import math
import random
import bpy
import bmesh
from mathutils import Vector

dest=Path(__file__).resolve().parents[1]/'Saved'/'Bake'
dest.mkdir(exist_ok=True,parents=True)
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
rng=random.Random(82)
for n in (0,2,3,4,5,6,7):
    name=f'Spall{n}'
    bm=bmesh.new()
    if n<4:
        bmesh.ops.create_icosphere(bm,subdivisions=2,radius=.5)
        for v in bm.verts:
            p=v.co
            p*=rng.uniform(.68,1.21)
            p.z=min(p.z,.24+.35*p.y+rng.uniform(-.07,.06))
            p.x+=p.z*rng.uniform(-.22,.19)
    elif n<6:
        bmesh.ops.create_cube(bm,size=1)
        bmesh.ops.bevel(bm,geom=list(bm.edges),offset=.085,segments=2,profile=.47,affect='EDGES')
        for v in bm.verts:
            v.co*=rng.uniform(.91,1.05)
            if v.co.x+v.co.y>.69:
                v.co-=Vector((rng.uniform(.04,.31),rng.uniform(.03,.16),0))
    else:
        verts=[bm.verts.new((x,y,-.04)) for x,y in [(-.49,-.41),(.45,-.18),(-.15,.49),(-.34,.32)]]
        face=bm.faces.new(verts)
        new=bmesh.ops.extrude_face_region(bm,geom=[face])
        for v in new['geom']:
            if isinstance(v,bmesh.types.BMVert):
                v.co.z=.04
    for axis in range(3):
        lo=min(v.co[axis] for v in bm.verts)
        hi=max(v.co[axis] for v in bm.verts)
        for v in bm.verts:
            v.co[axis]=(v.co[axis]-lo)/(hi-lo)-.5
    bmesh.ops.triangulate(bm,faces=list(bm.faces))
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.normal_update()
    uv=bm.loops.layers.uv.new()
    for f in bm.faces:
        drop=max(range(3),key=lambda j: abs(f.normal[j]))
        for p in f.loops:
            p[uv].uv=tuple(p.vert.co[j]+.5 for j in range(3) if j!=drop)
    mesh=bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj=bpy.data.objects.new(name,mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active=obj
    obj.select_set(True)
    bpy.ops.export_scene.fbx(filepath=str(dest/(name+'.fbx')),use_selection=True,object_types={'MESH'},
                             bake_anim=False,mesh_smooth_type='FACE',apply_unit_scale=True,axis_forward='-Y',axis_up='Z')
    obj.select_set(False)

# Collapsed lobes with a tapered, twisted filament. The exported pivot is
# inside the leading mass so a rotating seed does not orbit its own tail.
name='Embryo'
bm=bmesh.new()
bmesh.ops.create_icosphere(bm,subdivisions=3,radius=.5)
for v in bm.verts:
    x,y,z=v.co
    a=math.atan2(y,x)+z*3
    taper=max(0.,-.5*z+.48)**4
    width=1+.22*math.sin(3*a)+.11*math.sin(5*a+11*z)-2*taper
    v.co=Vector((x*width+.25*taper,y*width+.18*math.sin(2*a)*taper,z-.94*taper))
for f in bm.faces:
    f.smooth=True
bm.normal_update()
uv=bm.loops.layers.uv.new()
for f in bm.faces:
    for l in f.loops:
        p=l.vert.co
        l[uv].uv=(p.x+.4*p.z+.5,p.y-.8*p.z+.5)
mesh=bpy.data.meshes.new(name)
bm.to_mesh(mesh)
bm.free()
obj=bpy.data.objects.new(name,mesh)
bpy.context.collection.objects.link(obj)
bpy.context.view_layer.objects.active=obj
obj.select_set(True)
bpy.ops.export_scene.fbx(filepath=str(dest/(name+'.fbx')),use_selection=True,object_types={'MESH'},
                         bake_anim=False,mesh_smooth_type='FACE',apply_unit_scale=True,axis_forward='-Y',axis_up='Z')
